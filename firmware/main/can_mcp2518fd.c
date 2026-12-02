
/*
 * CAN-FD MCP2518FD -> moteus, ESP-IDF / XIAO ESP32-S3.
 * Preparado para integracao. NAO VALIDADO EM HARDWARE.
 * 1 Mbps arbitragem, 5 Mbps dados (BRS); IDs CAN standard e estendidos.
 * Verificar cristal/oscilador, transceiver, alimentacao e terminacoes antes de usar.
 */
#include "can_port.h"
#include "board.h"
#include "wire_le.h"
#include "esp_log.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "can_mcp2518fd";
static spi_device_handle_t devices[CAN_PORT_COUNT];
static SemaphoreHandle_t can_lock = NULL;
static bool can_ready = false;

/* Ajustar de acordo com o oscilador real da placa (40 ou 20 MHz).
   Um cristal de 4 MHz com PLL necessita de configuracao adicional. */
#ifndef MCP_SYSCLK_HZ
#define MCP_SYSCLK_HZ 40000000UL
#endif
#if MCP_SYSCLK_HZ != 40000000UL && MCP_SYSCLK_HZ != 20000000UL
#error "MCP_SYSCLK_HZ deve ser 40000000 ou 20000000 (sem PLL)"
#endif

#define MCP_RESET     0x0000u
#define MCP_READ      0x3000u
#define MCP_WRITE     0x2000u
#define REG_CiCON     0x000u
#define REG_CiNBTCFG  0x004u
#define REG_CiDBTCFG  0x008u
#define REG_CiTDC     0x00Cu
#define REG_CiFIFOCON1 0x05Cu
#define REG_CiFIFOSTA1 0x060u
#define REG_CiFIFOUA1  0x064u
#define REG_CiFIFOCON2 0x068u
#define REG_CiFIFOSTA2 0x06Cu
#define REG_CiFIFOUA2  0x070u
#define REG_CiFLTCON0  0x1D0u
#define REG_CiFLTOBJ0  0x1F0u
#define REG_CiMASK0    0x1F4u
#define REG_OSC        0xE00u
#define REG_ECCCON     0xE0Cu
#define RAM_START      0x400u
#define RAM_SIZE       2048u
#define CAN_STANDARD_MASK 0x7FFu
#define CAN_EXTENDED_MASK 0x1FFFFFFFu
#define CAN_EID_MASK      0x3FFFFu
#define MCP_IDE           (1u << 4)

/* Uma transferencia SPI por comando, sem separar cabecalho e dados. */
static esp_err_t mcp_io(spi_device_handle_t device, bool is_read, uint16_t addr, uint8_t *data, size_t len)
{
    if (!device || !data || len > 76 || (uint32_t)addr + len > 0x1000u) {
        return ESP_ERR_INVALID_ARG;
    }
    if (addr >= RAM_START && addr < RAM_START + RAM_SIZE &&
        (((addr | len) & 3u) != 0 || addr + len > RAM_START + RAM_SIZE)) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t tx[78] = {0}, rx[78] = {0};
    uint16_t cmd = (is_read ? MCP_READ : MCP_WRITE) | (addr & 0x0FFFu);
    tx[0] = (uint8_t)(cmd >> 8);
    tx[1] = (uint8_t)cmd;
    if (!is_read) memcpy(&tx[2], data, len);
    spi_transaction_t t = {
        .length = (2 + len) * 8,
        .tx_buffer = tx,
        .rx_buffer = is_read ? rx : NULL,
    };
    esp_err_t ret = spi_device_polling_transmit(device, &t);
    if (ret == ESP_OK && is_read) memcpy(data, &rx[2], len);
    return ret;
}

static esp_err_t reg_write(spi_device_handle_t device, uint16_t addr, uint32_t value)
{
    uint8_t d[4] = {
        (uint8_t)value, (uint8_t)(value >> 8),
        (uint8_t)(value >> 16), (uint8_t)(value >> 24)
    };
    return mcp_io(device, false, addr, d, 4);
}

static esp_err_t reg_read(spi_device_handle_t device, uint16_t addr, uint32_t *value)
{
    uint8_t d[4];
    esp_err_t e = mcp_io(device, true, addr, d, 4);
    if (e == ESP_OK) {
        *value = (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
                 ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    }
    return e;
}

static esp_err_t write_byte(spi_device_handle_t device, uint16_t addr, uint8_t value)
{
    return mcp_io(device, false, addr, &value, 1);
}

static esp_err_t mcp_reset(spi_device_handle_t device)
{
    uint8_t cmd[2] = {0x00, 0x00};
    spi_transaction_t t = { .length = 16, .tx_buffer = cmd };
    return spi_device_polling_transmit(device, &t);
}

/* O comprimento da trama e o alinhamento da RAM sao independentes. */
static size_t ram_transfer_size(size_t bytes)
{
    return (bytes + 3u) & ~(size_t)3u;
}

static uint8_t dlc_to_len(uint8_t dlc)
{
    static const uint8_t lens[16] = {
        0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64
    };
    return lens[dlc & 0x0F];
}

static uint8_t len_to_dlc(uint8_t len)
{
    if (len <= 8) return len;
    if (len <= 12) return 9;
    if (len <= 16) return 10;
    if (len <= 20) return 11;
    if (len <= 24) return 12;
    if (len <= 32) return 13;
    if (len <= 48) return 14;
    return 15;
}

static esp_err_t config_timing(spi_device_handle_t device)
{
    /* Valores dos campos sao (numero de TQ - 1), fCAN = SYSCLK.
       Pontos de amostragem proximos dos 66,6% recomendados pelo moteus.
       40 MHz: nominal 1+26+13 = 40 TQ, dados 1+4+3 = 8 TQ.
       20 MHz: nominal 1+12+7 = 20 TQ, dados 1+2+1 = 4 TQ. */
#if MCP_SYSCLK_HZ == 40000000UL
    const uint32_t nbt = (25u << 16) | (12u << 8) | 12u;
    const uint32_t dbt = (3u << 16) | (2u << 8) | 2u;
    const uint32_t tdco = 4u;
#else
    const uint32_t nbt = (11u << 16) | (6u << 8) | 6u;
    const uint32_t dbt = 1u << 16;
    const uint32_t tdco = 2u;
#endif
    esp_err_t e;
    if ((e = reg_write(device, REG_CiNBTCFG, nbt)) != ESP_OK) return e;
    if ((e = reg_write(device, REG_CiDBTCFG, dbt)) != ESP_OK) return e;
    /* TDCMOD=2 (automatico), TDCO calculado para o data bit time. */
    return reg_write(device, REG_CiTDC, (2u << 16) | (tdco << 8));
}

static esp_err_t init_controller(spi_device_handle_t device)
{
    esp_err_t e;
    e = mcp_reset(device);
    if (e != ESP_OK) goto fail;
    vTaskDelay(pdMS_TO_TICKS(10));

    uint32_t con = 0, osc = 0;
    e = reg_read(device, REG_CiCON, &con);
    if (e != ESP_OK) goto fail;
    if (((con >> 21) & 7u) != 4u) {
        ESP_LOGE(TAG, "Chip nao entrou em modo Configuration: CiCON=0x%08lX",
                 (unsigned long)con);
        e = ESP_FAIL; goto fail;
    }
    e = reg_read(device, REG_OSC, &osc);
    if (e != ESP_OK) goto fail;
    ESP_LOGI(TAG, "OSC=0x%08lX; frequencia assumida=%lu Hz",
             (unsigned long)osc, (unsigned long)MCP_SYSCLK_HZ);
    /* PLLEN (bit 0) e SCLKDIV (bit 4): esta implementacao requer ambos desligados. */
    if ((osc & ((1u << 0) | (1u << 4))) != 0) {
        ESP_LOGE(TAG, "PLL/divisor ativos: configuracao de clock nao suportada");
        e = ESP_ERR_NOT_SUPPORTED; goto fail;
    }

    /* Ativar ECC antes de inicializar RAM, para gerar paridade correta. */
    e = reg_write(device, REG_ECCCON, 1u);
    if (e != ESP_OK) goto fail;
    uint8_t zeros[64] = {0};
    for (uint16_t p = RAM_START; p < RAM_START + RAM_SIZE; p += sizeof(zeros)) {
        e = mcp_io(device, false, p, zeros, sizeof(zeros));
        if (e != ESP_OK) goto fail;
    }

    e = config_timing(device);
    if (e != ESP_OK) goto fail;

    /* Limit retries and leave the unused TEF and TXQ disabled. */
    con &= ~((1u << 19) | (1u << 20));
    con |= 1u << 16;
    e = reg_write(device, REG_CiCON, con);
    if (e != ESP_OK) goto fail;

    /* One pending TX frame and four RX frames per wheel. */
    e = reg_write(device, REG_CiFIFOCON1, (7u << 29) | 0x80u);
    if (e != ESP_OK) goto fail;
    e = reg_write(device, REG_CiFIFOCON2, (7u << 29) | (3u << 24) | 0x01u);
    if (e != ESP_OK) goto fail;

    /* Filtro0: aceitar todas as tramas e encaminhar para FIFO2. */
    e = reg_write(device, REG_CiFLTCON0, 0u);
    if (e != ESP_OK) goto fail;
    e = reg_write(device, REG_CiFLTOBJ0, 0u);
    if (e != ESP_OK) goto fail;
    e = reg_write(device, REG_CiMASK0, 0u);
    if (e != ESP_OK) goto fail;
    e = write_byte(device, REG_CiFLTCON0, 0x82u);
    if (e != ESP_OK) goto fail;

    /* REQOP=0: modo Normal CAN-FD. */
    con &= ~(7u << 24);
    e = reg_write(device, REG_CiCON, con);
    if (e != ESP_OK) goto fail;
    bool normal = false;
    for (int i = 0; i < 20; ++i) {
        e = reg_read(device, REG_CiCON, &con);
        if (e != ESP_OK) goto fail;
        if (((con >> 21) & 7u) == 0 && (con & (1u << 16))) { normal = true; break; }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (!normal) { e = ESP_ERR_TIMEOUT; goto fail; }
    return ESP_OK;

fail:
    ESP_LOGE(TAG, "Inicializacao MCP2518FD falhou: %s", esp_err_to_name(e));
    return e;
}

esp_err_t can_port_init(void)
{
    if (can_ready) return ESP_OK;
    const int chip_select[CAN_PORT_COUNT] = {PIN_CAN_CS_X, PIN_CAN_CS_Y, PIN_CAN_CS_Z};
    const spi_bus_config_t bus = {
        .miso_io_num = PIN_SPI_MISO, .mosi_io_num = PIN_SPI_MOSI, .sclk_io_num = PIN_SPI_SCK,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
        .data4_io_num = -1, .data5_io_num = -1, .data6_io_num = -1, .data7_io_num = -1,
        .max_transfer_sz = 128,
    };
    esp_err_t e = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
    if (e != ESP_OK) return e;
    can_lock = xSemaphoreCreateMutex();
    if (!can_lock) { e = ESP_ERR_NO_MEM; goto fail; }

    /* All chip selects must be inactive before sending the first SPI command. */
    for (unsigned axis = 0; axis < CAN_PORT_COUNT; ++axis) {
        const spi_device_interface_config_t config = {
            .clock_speed_hz = 10000000, .mode = 0, .spics_io_num = chip_select[axis],
            .queue_size = 1,
        };
        e = spi_bus_add_device(SPI2_HOST, &config, &devices[axis]);
        if (e != ESP_OK) goto fail;
    }
    for (unsigned axis = 0; axis < CAN_PORT_COUNT; ++axis) {
        e = init_controller(devices[axis]);
        ESP_LOGI(TAG, "CAN %c (GPIO %d): %s", "XYZ"[axis], chip_select[axis], esp_err_to_name(e));
        if (e != ESP_OK) goto fail;
    }
    can_ready = true;
    return ESP_OK;

fail:
    if (can_lock) { vSemaphoreDelete(can_lock); can_lock = NULL; }
    for (unsigned axis = 0; axis < CAN_PORT_COUNT; ++axis) {
        if (devices[axis]) {
            spi_bus_remove_device(devices[axis]);
            devices[axis] = NULL;
        }
    }
    spi_bus_free(SPI2_HOST);
    return e;
}

esp_err_t can_port_send(unsigned axis, const can_frame_t *f)
{
    if (axis >= CAN_PORT_COUNT || !f || f->id > CAN_EXTENDED_MASK || f->len > 64) return ESP_ERR_INVALID_ARG;
    if (!can_ready) return ESP_ERR_INVALID_STATE;
    spi_device_handle_t device = devices[axis];
    if (xSemaphoreTake(can_lock, pdMS_TO_TICKS(20)) != pdTRUE) return ESP_ERR_TIMEOUT;
    esp_err_t e;
    uint32_t sta = 0, ua = 0;
    e = reg_read(device, REG_CiFIFOSTA1, &sta);
    if (e != ESP_OK) goto done;
    if (!(sta & 1u)) { e = ESP_ERR_TIMEOUT; goto done; } /* FIFO cheia */
    e = reg_read(device, REG_CiFIFOUA1, &ua);
    if (e != ESP_OK) goto done;
    if ((ua & 0x0FFFu) > RAM_SIZE - 72) { e = ESP_FAIL; goto done; }

    uint8_t dlc = len_to_dlc(f->len);
    size_t ram_data_bytes = ram_transfer_size(dlc_to_len(dlc));
    uint8_t msg[72] = {0};
    const bool extended = f->id > CAN_STANDARD_MASK;
    const uint32_t sid = extended ? f->id >> 18 : f->id;
    const uint32_t eid = extended ? f->id & CAN_EID_MASK : 0;
    cc_write_le32(msg, sid | (eid << 11));
    msg[4] = (uint8_t)(0x80u | (f->len <= 8 ? 0x40u : 0) | (extended ? MCP_IDE : 0) | dlc);
    memcpy(&msg[8], f->data, f->len);
    e = mcp_io(device, false, RAM_START + (ua & 0x0FFFu), msg, 8u + ram_data_bytes);
    if (e != ESP_OK) goto done;
    /* Byte 1 de CiFIFOCON1: UINC + TXREQ. */
    e = write_byte(device, REG_CiFIFOCON1 + 1u, 0x03u);

done:
    xSemaphoreGive(can_lock);
    return e;
}

bool can_port_recv(unsigned axis, can_frame_t *f)
{
    if (axis >= CAN_PORT_COUNT || !f || !can_ready) return false;
    spi_device_handle_t device = devices[axis];
    if (xSemaphoreTake(can_lock, 0) != pdTRUE) return false;
    bool valid = false;
    uint32_t sta = 0, ua = 0;
    if (reg_read(device, REG_CiFIFOSTA2, &sta) != ESP_OK || !(sta & 1u)) goto done;
    if (reg_read(device, REG_CiFIFOUA2, &ua) != ESP_OK ||
        (ua & 0x0FFFu) > RAM_SIZE - 72) goto done;

    uint8_t header[8] = {0};
    uint16_t addr = RAM_START + (ua & 0x0FFFu);
    if (mcp_io(device, true, addr, header, 8) != ESP_OK) goto done;
    uint8_t dlc = header[4] & 0x0Fu;
    uint8_t n = dlc_to_len(dlc);
    bool ide = (header[4] & MCP_IDE) != 0;
    bool fd = (header[4] & (1u << 7)) != 0;
    bool rtr = (header[4] & (1u << 5)) != 0;
    const uint32_t object_id = cc_read_le32(header);
    const uint32_t sid = object_id & CAN_STANDARD_MASK;
    const uint32_t eid = (object_id >> 11) & CAN_EID_MASK;
    const uint32_t id = ide ? (sid << 18) | eid : sid;

    if (!rtr && (fd || n <= 8u)) {
        can_frame_t result = { .id = id, .len = n };
        const size_t ram_data_bytes = ram_transfer_size(n);
        if (n == 0 || mcp_io(device, true, addr + 8u, result.data, ram_data_bytes) == ESP_OK) {
            memset(result.data + n, 0, ram_data_bytes - n);
            *f = result;
            valid = true;
        }
    }
    /* Retirar a trama da FIFO (inclusive tramas que nao interessam). */
    if (write_byte(device, REG_CiFIFOCON2 + 1u, 0x01u) != ESP_OK) valid = false;
done:
    xSemaphoreGive(can_lock);
    return valid;
}
