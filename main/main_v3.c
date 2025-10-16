#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include <math.h>

#include "driver/i2c.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "esp_check.h"

#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"

#include "esp_http_client.h"
#include "mqtt_client.h"
#include "esp_adc/adc_oneshot.h"

/* CALIBRAR */
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

// Configuracion de THINGSBOARD
#ifndef TB_TOKEN
#define TB_TOKEN "95llmoDs26v1kc81U5qF"   
#endif
 
 //Clase
/*#define WIFI_SSID "SBC"       
#define WIFI_PASS "SBCwifi$"  */

//Casa Laura
/*#define WIFI_SSID "DIGIFIBRA-RNbd"      
#define WIFI_PASS "4db4x9edU55Q"*/

//Casa Andrew
#define WIFI_SSID "DIGIFIBRA-sxh4"
#define WIFI_PASS "PxDYDfs4d4"

//GPIO_34 para el LDR
#define LDR_ADC_CHANNEL   ADC_CHANNEL_6     
#define LDR_ATTEN         ADC_ATTEN_DB_12
#define LDR_BITWIDTH      ADC_BITWIDTH_DEFAULT

#define LDR_PERIOD_MS     300
#define PUB_PERIOD_MS     5000

#define VDD_MV        3300          
#define R_FIXED_OHMS  10000   
#define LDR_A_OHMS    50000.0       
#define LDR_GAMMA     0.8


/* PINES DE SENSOR TyH con I2C*/
#define I2C_MASTER_PORT         I2C_NUM_0
#define I2C_MASTER_SDA_IO       GPIO_NUM_21      
#define I2C_MASTER_SCL_IO       GPIO_NUM_22
#define I2C_MASTER_FREQ_HZ      100000           
#define I2C_MASTER_TIMEOUT_MS   1000

#define AHT10_ADDR              0x38
#define AHT10_CMD_CALIBRATE     0xE1   // datasheet
#define AHT10_CMD_TRIGGER       0xAC   // datasheet
#define AHT10_CMD_SOFTRESET     0xBA   // datasheet
#define AHT10_STATUS_BUSY       0x80
#define AHT10_STATUS_CALIBRATED 0x08

static adc_cali_handle_t g_cali = NULL;

static volatile int g_ldr_mv = -1;
static volatile double g_ldr_ohms = 0.0;
static volatile double g_ldr_lux = 0.0;
static const char *TAG = "APP";

// ---------- Globals ----------
static adc_oneshot_unit_handle_t g_adc = NULL;
static volatile int g_ldr_raw = 0;

static const char *TB_HTTP_URL_FMT = "http://demo.thingsboard.io/api/v1/%s/telemetry";
static esp_mqtt_client_handle_t g_mqtt = NULL;

// ---------- Wi-Fi sync ----------
static EventGroupHandle_t s_wifi_eg = NULL;
#define WIFI_CONNECTED_BIT BIT0

static bool   init_adc_calibration(adc_unit_t unit, adc_atten_t atten, adc_cali_handle_t *out);
static int    adc_raw_to_mv(int raw);
static double mv_to_ldr_ohms(int vout_mv);
static double ldr_ohms_to_lux(double r_ohms);

static void ip_event_handler(void* arg, esp_event_base_t base, int32_t id, void* data)
{
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_wifi_eg, WIFI_CONNECTED_BIT);
    }
}

// Conecta a SSID/PASS y espera IP
static esp_err_t connect_wifi(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t wic = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wic));

    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &ip_event_handler, NULL));

    
    s_wifi_eg = xEventGroupCreate();

    wifi_config_t cfg = {0};
    strncpy((char*)cfg.sta.ssid, WIFI_SSID, sizeof(cfg.sta.ssid));
    strncpy((char*)cfg.sta.password, WIFI_PASS, sizeof(cfg.sta.password));
    cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_connect());

    EventBits_t bits = xEventGroupWaitBits(s_wifi_eg, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(15000));
    if (!(bits & WIFI_CONNECTED_BIT)) {
        ESP_LOGE(TAG, "No se obtuvo IP en 15s");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Wi-Fi conectado y con IP");
    return ESP_OK;
}

/*  ADC  */
static esp_err_t init_adc(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &g_adc));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = LDR_BITWIDTH,
        .atten = LDR_ATTEN,   // 12 dB recomendado para VDD=3.3V
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(g_adc, LDR_ADC_CHANNEL, &chan_cfg));

    if (init_adc_calibration(ADC_UNIT_1, LDR_ATTEN, &g_cali)) {
        ESP_LOGI(TAG, "ADC calibrado OK");
    } else {
        ESP_LOGW(TAG, "ADC sin calibración (precisión menor)");
    }
    return ESP_OK;
}

static void ldr_task(void *arg)
{
    for (;;) {
        int raw = 0;
        if (g_adc) {
            esp_err_t err = adc_oneshot_read(g_adc, LDR_ADC_CHANNEL, &raw);
            if (err != ESP_OK) ESP_LOGW(TAG, "adc read err=%s", esp_err_to_name(err));
        }
        g_ldr_raw = raw;

        int mv = adc_raw_to_mv(raw);
        g_ldr_mv = mv;

        double r = (mv > 0) ? mv_to_ldr_ohms(mv) : INFINITY;
        g_ldr_ohms = r;

        double lux = ldr_ohms_to_lux(r);
        g_ldr_lux = lux;

        
        ESP_LOGI(TAG, "raw=%d mv=%d R=%.0fΩ lux=%.1f", raw, mv, r, lux);

        vTaskDelay(pdMS_TO_TICKS(LDR_PERIOD_MS));
    }
}
/* Enviar HTTP -> THINGSBOARD */
static void tb_http_task(void *arg)
{
    char url[160];
    snprintf(url, sizeof(url), TB_HTTP_URL_FMT, TB_TOKEN);

    for (;;) {
        char payload[64];
        
		snprintf(payload, sizeof(payload),
         "{\"ldr_raw\":%d,\"mv\":%d,\"ohms\":%.1f,\"lux\":%.1f}",
         g_ldr_raw, g_ldr_mv, g_ldr_ohms, g_ldr_lux);

        esp_http_client_config_t cfg = { .url = url, .timeout_ms = 4000 };
        esp_http_client_handle_t c = esp_http_client_init(&cfg);
        if (!c) { vTaskDelay(pdMS_TO_TICKS(PUB_PERIOD_MS)); continue; }

        esp_http_client_set_method(c, HTTP_METHOD_POST);
        esp_http_client_set_header(c, "Content-Type", "application/json");
        esp_http_client_set_post_field(c, payload, strlen(payload));

        
        esp_err_t err = esp_http_client_perform(c);
        if (err != ESP_OK) {
            ESP_LOGW("TB_HTTP","POST err=%s", esp_err_to_name(err));
        } else {
            int status = esp_http_client_get_status_code(c);
            int len = esp_http_client_get_content_length(c);
            ESP_LOGI("TB_HTTP","status=%d len=%d", status, len);
        }

        esp_http_client_cleanup(c);
        vTaskDelay(pdMS_TO_TICKS(PUB_PERIOD_MS));
    }
}


/* Enviar MQTT -> THINGSBOARD */
static void mqtt_start(void)
{
    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = "mqtt://demo.thingsboard.io:1883",
        .credentials.username = TB_TOKEN
    };
    g_mqtt = esp_mqtt_client_init(&cfg);
    esp_mqtt_client_start(g_mqtt);
}

static void tb_mqtt_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500)); 
    for (;;) {
        char payload[64];
       
        snprintf(payload, sizeof(payload),
         "{\"ldr_raw\":%d,\"mv\":%d,\"ohms\":%.0f,\"lux\":%.1f}",
         g_ldr_raw, g_ldr_mv, g_ldr_ohms, g_ldr_lux);

        esp_mqtt_client_publish(g_mqtt, "v1/devices/me/telemetry", payload, 0, 1, 0);
        vTaskDelay(pdMS_TO_TICKS(PUB_PERIOD_MS));
    }
}

static bool init_adc_calibration(adc_unit_t unit, adc_atten_t atten, adc_cali_handle_t *out)
{
    adc_cali_handle_t handle = NULL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cfg = {
        .unit_id = unit,
        .atten = atten,
        .bitwidth = LDR_BITWIDTH,
    };
    if (adc_cali_create_scheme_curve_fitting(&cfg, &handle) == ESP_OK) {
        calibrated = true;
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cfg = {
        .unit_id = unit,
        .atten = atten,
        .bitwidth = LDR_BITWIDTH,
    };
    if (adc_cali_create_scheme_line_fitting(&cfg, &handle) == ESP_OK) {
        calibrated = true;
    }
#endif

    if (calibrated) *out = handle;
    return calibrated;
}

static int adc_raw_to_mv(int raw)
{
    if (g_cali) {
        int mv = 0;
        if (adc_cali_raw_to_voltage(g_cali, raw, &mv) == ESP_OK) return mv;
    }
    
    return -1;
}

// Convierte mV del divisor a resistencia del LDR
static double mv_to_ldr_ohms(int vout_mv)
{
    if (vout_mv <= 0 || vout_mv >= VDD_MV) return INFINITY;  // saturación
    // CORRECTO cuando Vout es el nodo entre LDR (a VDD) y R_FIXED (a GND),
    // es decir, Vout = tensión EN R_FIXED.
    return (double)R_FIXED_OHMS * ((double)(VDD_MV - vout_mv) / (double)vout_mv);
}

// Estima lux a partir de la resistencia (modelo potencia)
static double ldr_ohms_to_lux(double r_ohms)
{
    // LUX = (R/A)^(-1/gamma)
    if (r_ohms <= 0) return 0.0;
    double lux = pow(r_ohms / LDR_A_OHMS, -1.0 / LDR_GAMMA);
    return lux*10;
}


/* ===================== I2C helpers ===================== */
static esp_err_t i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_PORT, &conf));
    return i2c_driver_install(I2C_MASTER_PORT, conf.mode, 0, 0, 0);
}

static esp_err_t aht10_write_cmd(uint8_t cmd, const uint8_t *data, size_t len)
{
    i2c_cmd_handle_t link = i2c_cmd_link_create();
    i2c_master_start(link);
    i2c_master_write_byte(link, (AHT10_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(link, cmd, true);
    if (data && len) i2c_master_write(link, (uint8_t*)data, len, true);
    i2c_master_stop(link);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_PORT, link, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
    i2c_cmd_link_delete(link);
    return ret;
}

static esp_err_t aht10_read_bytes(uint8_t *buf, size_t len)
{
    if (!buf || !len) return ESP_ERR_INVALID_ARG;
    i2c_cmd_handle_t link = i2c_cmd_link_create();
    i2c_master_start(link);
    i2c_master_write_byte(link, (AHT10_ADDR << 1) | I2C_MASTER_READ, true);
    if (len > 1) {
        i2c_master_read(link, buf, len - 1, I2C_MASTER_ACK);
    }
    i2c_master_read_byte(link, buf + len - 1, I2C_MASTER_NACK);
    i2c_master_stop(link);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_PORT, link, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
    i2c_cmd_link_delete(link);
    return ret;
}

/* ===================== AHT10 driver mínimo ===================== */
static const char *TAG_AHT = "AHT10";
static volatile float g_aht_temp_c = NAN;
static volatile float g_aht_rh = NAN;

static esp_err_t aht10_init(void)
{
    // Soft reset
    ESP_RETURN_ON_ERROR(aht10_write_cmd(AHT10_CMD_SOFTRESET, NULL, 0), TAG_AHT, "softreset");
    vTaskDelay(pdMS_TO_TICKS(20));

    // Calibración: 0xE1 0x08 0x00 (datasheet)
    uint8_t calib[2] = {0x08, 0x00};
    ESP_RETURN_ON_ERROR(aht10_write_cmd(AHT10_CMD_CALIBRATE, calib, sizeof(calib)), TAG_AHT, "calibrate");
    vTaskDelay(pdMS_TO_TICKS(10));

    // Lee estado para comprobar bit de calibrado (opcional)
    uint8_t rx[6] = {0};
    esp_err_t ret = aht10_read_bytes(rx, sizeof(rx));
    if (ret == ESP_OK) {
        if (!(rx[0] & AHT10_STATUS_CALIBRATED)) {
            ESP_LOGW(TAG_AHT, "Sensor aún no marcado como calibrado (status=0x%02X)", rx[0]);
        }
    }
    return ESP_OK;
}

static esp_err_t aht10_trigger_and_read(float *out_temp_c, float *out_rh)
{
    if (!out_temp_c || !out_rh) return ESP_ERR_INVALID_ARG;

    // Trigger medición: 0xAC 0x33 0x00 (datasheet)
    uint8_t trig[2] = {0x33, 0x00};
    ESP_RETURN_ON_ERROR(aht10_write_cmd(AHT10_CMD_TRIGGER, trig, sizeof(trig)), TAG_AHT, "trigger");

    // Espera a que deje de estar ocupado
    const int max_tries = 20;
    uint8_t buf[6] = {0};
    for (int i = 0; i < max_tries; ++i) {
        ESP_RETURN_ON_ERROR(aht10_read_bytes(buf, sizeof(buf)), TAG_AHT, "read");
        if (!(buf[0] & AHT10_STATUS_BUSY)) break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    if (buf[0] & AHT10_STATUS_BUSY) {
        ESP_LOGE(TAG_AHT, "Timeout: sensor ocupado (status=0x%02X)", buf[0]);
        return ESP_ERR_TIMEOUT;
    }

    // Parseo 20 bits humedad y 20 bits temperatura (orden de bytes según datasheet)
    // RH_raw: [19:0] = b1(7:0) b2(7:0) b3(7:4)
    // T_raw : [19:0] = b3(3:0) b4(7:0) b5(7:0)
    uint32_t rh_raw = ((uint32_t)buf[1] << 12) | ((uint32_t)buf[2] << 4) | ((buf[3] >> 4) & 0x0F);
    uint32_t t_raw  = ((uint32_t)(buf[3] & 0x0F) << 16) | ((uint32_t)buf[4] << 8) | (uint32_t)buf[5];

    // Conversión a unidades físicas (datasheet):
    // RH% = rh_raw / 2^20 * 100
    // T(°C) = t_raw / 2^20 * 200 - 50
    const float denom = 1048576.0f; // 2^20
    float rh = (rh_raw * 100.0f) / denom;
    float tc = (t_raw * 200.0f) / denom - 50.0f;

    // Limita rangos razonables
    if (rh < 0.f) {
		rh = 0.f; 
	}
	if (rh > 100.f) {
		rh = 100.f;
	}

    *out_temp_c = tc;
    *out_rh = rh;
    return ESP_OK;
}

/* Tarea periódica para log por monitor serie */
static void aht10_task(void *arg)
{
    for (;;) {
        float t, h;
        esp_err_t err = aht10_trigger_and_read(&t, &h);
        if (err == ESP_OK) {
            g_aht_temp_c = t;
            g_aht_rh = h;
            ESP_LOGI(TAG_AHT, "Temp=%.2f °C  Hum=%.1f %%", t, h);
        } else {
            ESP_LOGW(TAG_AHT, "Lectura AHT10 fallida: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(2000)); // cada 2 s
    }
}





// ---------- app_main ----------
void app_main(void)
{
    // 1) NVS siempre primero
    ESP_ERROR_CHECK(nvs_flash_init());

    // 2) Conecta Wi-Fi y espera IP
    ESP_ERROR_CHECK(connect_wifi());

    // 3) Ahora que hay IP, arranca ADC + THINGSBOARD
    ESP_ERROR_CHECK(init_adc());
    mqtt_start();
    xTaskCreate(ldr_task,     "ldr",     3072, NULL, 5, NULL);
    xTaskCreate(tb_http_task, "tb_http", 4096, NULL, 5, NULL);
    xTaskCreate(tb_mqtt_task, "tb_mqtt", 4096, NULL, 5, NULL);
    // 2.5) Inicia I2C y AHT10
		ESP_ERROR_CHECK(i2c_master_init());
ESP_ERROR_CHECK(aht10_init());
xTaskCreate(aht10_task, "aht10", 3072, NULL, 5, NULL);

}
