// main/bme680_port.c  (PORT CORRECTO PARA BME68X)
#include <string.h>
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bme68x.h"

#ifndef BME680_I2C_PORT
#define BME680_I2C_PORT I2C_NUM_0
#endif

// read(reg_addr, reg_data, len, intf_ptr)
int8_t user_i2c_read(uint8_t reg_addr, uint8_t *data, uint32_t len, void *intf_ptr)
{
    uint8_t addr = *(uint8_t*)intf_ptr;  // 0x76 u 0x77
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (!cmd) return BME68X_E_COM_FAIL;

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_READ, true);
    if (len > 1) i2c_master_read(cmd, data, len - 1, I2C_MASTER_ACK);
    i2c_master_read_byte(cmd, data + len - 1, I2C_MASTER_NACK);
    i2c_master_stop(cmd);

    esp_err_t err = i2c_master_cmd_begin(BME680_I2C_PORT, cmd, pdMS_TO_TICKS(200));
    i2c_cmd_link_delete(cmd);
    return (err == ESP_OK) ? BME68X_OK : BME68X_E_COM_FAIL;
}

// write(reg_addr, reg_data, len, intf_ptr)
int8_t user_i2c_write(uint8_t reg_addr, const uint8_t *data, uint32_t len, void *intf_ptr)
{
    uint8_t addr = *(uint8_t*)intf_ptr;
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (!cmd) return BME68X_E_COM_FAIL;

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    i2c_master_write(cmd, (uint8_t*)data, len, true);
    i2c_master_stop(cmd);

    esp_err_t err = i2c_master_cmd_begin(BME680_I2C_PORT, cmd, pdMS_TO_TICKS(200));
    i2c_cmd_link_delete(cmd);
    return (err == ESP_OK) ? BME68X_OK : BME68X_E_COM_FAIL;
}

// delay_us(us, intf_ptr)
void user_delay_us(uint32_t period, void *intf_ptr)
{
    (void)intf_ptr;
    // Para periodos > 1000 us, usa vTaskDelay
    if (period >= 1000) vTaskDelay(pdMS_TO_TICKS((period + 999) / 1000));
    else esp_rom_delay_us(period); // si tienes <esp_timer.h> / ROM delay
}
