#include "imu.h"
#include <math.h>
#include <string.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "board.h"

static const char *TAG = "imu";
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_mpu, s_mag;
static bool s_mag_ok;
static const int8_t R_IMU[3][3] = IMU_MAP;
static const int8_t R_MAG[3][3] = MAG_MAP;

/* MPU-6050 / MPU-6500: giroscópio +-500 dps (65.5 LSB/dps), acelerómetro +-4 g (8192 LSB/g) */
#define GYRO_LSB_PER_DPS  65.5f
#define ACC_LSB_PER_G     8192.0f
/* LIS3MDL: +-4 gauss = 6842 LSB/gauss; 1 gauss = 100 uT */
#define MAG_UT_PER_LSB    (100.0f / 6842.0f)

static esp_err_t wr(i2c_master_dev_handle_t d, uint8_t reg, uint8_t v)
{
    uint8_t b[2] = { reg, v };
    return i2c_master_transmit(d, b, 2, 20);
}

static esp_err_t rd(i2c_master_dev_handle_t d, uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(d, &reg, 1, buf, n, 20);
}

static void map3(const int8_t R[3][3], const float in[3], float out[3])
{
    for (int i = 0; i < 3; i++) out[i] = R[i][0] * in[0] + R[i][1] * in[1] + R[i][2] * in[2];
}

static esp_err_t find_sensor(const uint16_t addresses[2], uint8_t id_reg,
                             uint8_t expected_id, uint8_t alternate_id,
                             i2c_master_dev_handle_t *dev, uint8_t *id)
{
    for (unsigned i = 0; i < 2; ++i) {
        const uint16_t addr = addresses[i];
        esp_err_t err = i2c_master_probe(s_bus, addr, 20);
        if (err == ESP_ERR_NOT_FOUND) continue;
        if (err != ESP_OK) return err;

        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addr,
            .scl_speed_hz = I2C_FREQ_HZ,
        };
        i2c_master_dev_handle_t candidate;
        err = i2c_master_bus_add_device(s_bus, &cfg, &candidate);
        if (err != ESP_OK) return err;

        uint8_t value = 0;
        err = rd(candidate, id_reg, &value, 1);
        if (err == ESP_OK && (value == expected_id || value == alternate_id)) {
            *dev = candidate;
            *id = value;
            ESP_LOGI(TAG, "I2C 0x%02x: WHO_AM_I=0x%02x", (unsigned)addr, value);
            return ESP_OK;
        }
        if (err == ESP_OK) {
            ESP_LOGW(TAG, "I2C 0x%02x: unsupported WHO_AM_I=0x%02x", (unsigned)addr, value);
        } else {
            ESP_LOGW(TAG, "I2C 0x%02x: WHO_AM_I read failed: %s", (unsigned)addr, esp_err_to_name(err));
        }
        err = i2c_master_bus_rm_device(candidate);
        if (err != ESP_OK) return err;
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t imu_init(void)
{
    static const uint16_t mpu_addresses[] = {MPU6050_ADDR, MPU_ADDR_ALT};
    static const uint16_t mag_addresses[] = {LIS3MDL_ADDR, LIS3MDL_ADDR_ALT};
    s_mag_ok = false;
    i2c_master_bus_config_t bc = {
        .i2c_port = I2C_NUM_0, .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true,
    };
    esp_err_t e = i2c_new_master_bus(&bc, &s_bus);
    if (e != ESP_OK) return e;

    uint8_t id = 0;
    e = find_sensor(mpu_addresses, 0x75, 0x68, 0x70, &s_mpu, &id);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "MPU-6050/MPU-6500 unavailable: %s", esp_err_to_name(e));
        return e;
    }
    const bool mpu6500 = id == 0x70;
    e = wr(s_mpu, 0x6B, 0x01);                  /* clock */
    if (e == ESP_OK) e = wr(s_mpu, 0x1A, 0x03); /* gyro DLPF */
    if (e == ESP_OK) e = wr(s_mpu, 0x1B, 0x08); /* gyro +/-500 dps */
    if (e == ESP_OK) e = wr(s_mpu, 0x1C, 0x08); /* accelerometer +/-4 g */
    if (e == ESP_OK && mpu6500) e = wr(s_mpu, 0x1D, 0x03); /* MPU-6500 accelerometer DLPF */
    if (e == ESP_OK) e = wr(s_mpu, 0x19, 4);    /* 1 kHz / (1 + 4) */
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "MPU configuration failed: %s", esp_err_to_name(e));
        return e;
    }
    ESP_LOGI(TAG, "%s ready", mpu6500 ? "MPU-6500" : "MPU-6050");

    uint8_t mag_id = 0;
    e = find_sensor(mag_addresses, 0x0F, 0x3D, 0x3D, &s_mag, &mag_id);
    if (e == ESP_OK) e = wr(s_mag, 0x20, 0x7C); /* CTRL_REG1 */
    if (e == ESP_OK) e = wr(s_mag, 0x21, 0x00); /* CTRL_REG2 */
    if (e == ESP_OK) e = wr(s_mag, 0x22, 0x00); /* CTRL_REG3 */
    if (e == ESP_OK) e = wr(s_mag, 0x23, 0x0C); /* CTRL_REG4 */
    if (e == ESP_OK) e = wr(s_mag, 0x24, 0x40); /* CTRL_REG5 */
    s_mag_ok = e == ESP_OK;
    if (s_mag_ok) {
        ESP_LOGI(TAG, "LIS3MDL ready");
    } else {
        ESP_LOGW(TAG, "LIS3MDL unavailable: %s", esp_err_to_name(e));
    }
    return ESP_OK;
}

esp_err_t imu_read(imu_sample_t *o)
{
    uint8_t b[14];
    esp_err_t e = rd(s_mpu, 0x3B, b, sizeof(b));
    if (e != ESP_OK) return e;
    int16_t v[7];
    for (int i = 0; i < 7; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    float acc[3], gyr[3];
    for (int i = 0; i < 3; i++) {
        acc[i] = v[i] / ACC_LSB_PER_G * 9.80665f;
        gyr[i] = v[4 + i] / GYRO_LSB_PER_DPS * (float)M_PI / 180.0f;
    }
    map3(R_IMU, acc, o->accel);
    map3(R_IMU, gyr, o->gyro);
    return ESP_OK;
}

esp_err_t mag_read(float m[3])
{
    if (!s_mag_ok) return ESP_ERR_NOT_FOUND;
    uint8_t b[6];
    esp_err_t e = rd(s_mag, 0x28 | 0x80, b, 6);              /* auto-incremento: bit 7 */
    if (e != ESP_OK) return e;
    float raw[3];
    for (int i = 0; i < 3; i++) raw[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8)) * MAG_UT_PER_LSB;
    map3(R_MAG, raw, m);
    return ESP_OK;
}

bool imu_mag_present(void) { return s_mag_ok; }
