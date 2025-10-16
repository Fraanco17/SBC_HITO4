#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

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
#include <driver/i2c.h>
#include <bme68x.h>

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
/*#define WIFI_SSID "DIGIFIBRA-sxh4"
#define WIFI_PASS "PxDYDfs4d4"*/

//Pablito
/*#define WIFI_SSID "HONOR Magic7 Pro"
#define WIFI_PASS "12345678"*/

//Laura
/*#define WIFI_SSID "realme GT Neo2 5G"
#define WIFI_PASS "contrasena"*/
#define WIFI_SSID "Laurita"
#define WIFI_PASS "soylokita"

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

/* SENSOR BME680 */
#define I2C_SDA_GPIO      21   
#define I2C_SCL_GPIO      22   
#define I2C_FREQ_HZ       50000
#define I2C_TIMEOUT_MS    200
#define BME680_ADDR       0x77 

typedef struct {
    float t_c;        // temperatura (°C)
    float rh;         // humedad (%)
    float p_hpa;      
    float gas_ohm;    
    TickType_t ts;    // última actualización
} bme_snapshot_t;

static bme_snapshot_t g_bme = {0};
static SemaphoreHandle_t g_bme_mutex = NULL;

int8_t user_i2c_read (uint8_t reg_addr, uint8_t *data, uint32_t len, void *intf_ptr);
int8_t user_i2c_write(uint8_t reg_addr, const uint8_t *data, uint32_t len, void *intf_ptr);
void   user_delay_us(uint32_t period, void *intf_ptr);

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

static const char *TAG_BME = "BME680";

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
static bool bme_get_snapshot(bme_snapshot_t *out)
{
    if (!out || !g_bme_mutex) return false;
    if (xSemaphoreTake(g_bme_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return false;
    *out = g_bme;
    xSemaphoreGive(g_bme_mutex);
    return true;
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
        char payload[160];
        bme_snapshot_t snap;
    	bool have_bme = bme_get_snapshot(&snap);
    	if(have_bme){
		 	snprintf(payload, sizeof(payload),
         	"{\"ldr_raw\":%d,\"mv\":%d,\"ohms\":%.1f,\"lux\":%.1f, " "\"t_c\":%.2f,\"rh\":%.2f}",
         	g_ldr_raw, g_ldr_mv, g_ldr_ohms, g_ldr_lux, snap.t_c, snap.rh);
         }else {
		 	snprintf(payload, sizeof(payload),
    	 	"{\"ldr_raw\":%d,\"mv\":%d,\"ohms\":%.1f,\"lux\":%.1f}",
    	 	g_ldr_raw, g_ldr_mv, g_ldr_ohms, g_ldr_lux);
		 }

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
        .credentials.username = TB_TOKEN,
        .session.keepalive = 30,
    	.network.disable_auto_reconnect = false
    };
    g_mqtt = esp_mqtt_client_init(&cfg);
    esp_mqtt_client_start(g_mqtt);
}

static void tb_mqtt_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500)); 
    for (;;) {
        char payload[64];
        bme_snapshot_t snap;
    	bool have_bme = bme_get_snapshot(&snap);
    	if(have_bme){
			snprintf(payload, sizeof(payload),
         	"{\"ldr_raw\":%d,\"mv\":%d,\"ohms\":%.1f,\"lux\":%.1f, " "\"t_c\":%.2f,\"rh\":%.2f}",
         	g_ldr_raw, g_ldr_mv, g_ldr_ohms, g_ldr_lux, snap.t_c, snap.rh);
		}else{
			snprintf(payload, sizeof(payload),
         	"{\"ldr_raw\":%d,\"mv\":%d,\"ohms\":%.0f,\"lux\":%.1f}",
         	g_ldr_raw, g_ldr_mv, g_ldr_ohms, g_ldr_lux);
		}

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

/* Configuracion i2c */

static esp_err_t i2c_init_master(void)
{
    i2c_config_t cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
        .clk_flags = 0
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_NUM_0, &cfg));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0));
    return ESP_OK;
}

/* Lectura sensor */

static void bme680_task(void *arg)
{
    struct bme68x_dev dev = {0};

    dev.intf     = BME68X_I2C_INTF;
    dev.read     = user_i2c_read;
    dev.write    = user_i2c_write;
    dev.delay_us = user_delay_us;
    dev.amb_temp = 25;

    /* Intenta ambas direcciones I²C típicas según SDO/ADDR */
    uint8_t i2c_addr_candidates[2] = { 0x76, 0x77 };
    uint8_t found_addr = 0;

    for (int i = 0; i < 2; ++i) {
        uint8_t addr = i2c_addr_candidates[i];
        dev.intf_ptr = &addr;
        int8_t rs = bme68x_init(&dev);
        if (rs == BME68X_OK) {
            found_addr = addr;
            break;
        }
        ESP_LOGW(TAG_BME, "bme68x_init addr 0x%02X err=%d", addr, rs);
        dev.delay_us(2000, dev.intf_ptr);
    }

    if (!found_addr) {
        ESP_LOGE(TAG_BME, "No se detectó BME680 en 0x76 ni 0x77. Revisa cableado/pull-ups/CS.");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG_BME, "BME680 detectado en 0x%02X", found_addr);

    /* Configuración de T/P/H + filtro */
    struct bme68x_conf conf = {
        .os_hum  = BME68X_OS_2X,
        .os_pres = BME68X_OS_4X,
        .os_temp = BME68X_OS_8X,
        .filter  = BME68X_FILTER_SIZE_3,
        .odr     = BME68X_ODR_NONE
    };
    int8_t rs = bme68x_set_conf(&conf, &dev);
    if (rs != BME68X_OK) {
        ESP_LOGE(TAG_BME, "set_conf err=%d", rs);
    }

    /* Calentador para gas (opcional) */
    struct bme68x_heatr_conf heat = {
        .enable          = BME68X_ENABLE,
        .heatr_temp      = 300,     // °C
        .heatr_dur       = 100,     // ms
        .profile_len     = 0,
        .heatr_temp_prof = NULL,
        .heatr_dur_prof  = NULL
    };
    rs = bme68x_set_heatr_conf(BME68X_FORCED_MODE, &heat, &dev);
    if (rs != BME68X_OK) {
        ESP_LOGE(TAG_BME, "set_heatr_conf err=%d", rs);
    }

    struct bme68x_data data = {0};
    uint8_t n_fields = 0;

    for (;;) {
        /* 1 medición en FORCED */
        rs = bme68x_set_op_mode(BME68X_FORCED_MODE, &dev);
        if (rs != BME68X_OK) {
            ESP_LOGW(TAG_BME, "set_op_mode err=%d", rs);
        }

        /* Espera duración TPH + heater */
        uint32_t dur_us = bme68x_get_meas_dur(BME68X_FORCED_MODE, &conf, &dev);
        dev.delay_us(dur_us + (heat.heatr_dur * 1000U), dev.intf_ptr);

        /* Lee datos */
        rs = bme68x_get_data(BME68X_FORCED_MODE, &data, &n_fields, &dev);
        if (rs == BME68X_OK && n_fields > 0) {
            float t_c     = data.temperature;
            float rh      = data.humidity;
            float p_hpa   = data.pressure / 100.0f;
            float gas_ohm = data.gas_resistance;

            /* Actualiza snapshot global de forma thread-safe */
            if (g_bme_mutex && xSemaphoreTake(g_bme_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                g_bme.t_c     = t_c;
                g_bme.rh      = rh;
                g_bme.p_hpa   = p_hpa;
                g_bme.gas_ohm = gas_ohm;
                g_bme.ts      = xTaskGetTickCount();
                xSemaphoreGive(g_bme_mutex);
            }

            ESP_LOGI(TAG_BME, "T=%.2f °C RH=%.2f %% P=%.2f hPa Gas=%.0f Ω",
                     t_c, rh, p_hpa, gas_ohm);
        } else {
            ESP_LOGW(TAG_BME, "get_data rs=%d n=%u", rs, n_fields);
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}


// Añade esto cerca de i2c_scan()
static bool bme680_read_chip_id(uint8_t addr, uint8_t *out_id) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, 0xD0, true); // CHIP_ID
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, out_id, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    esp_err_t err = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(50));
    i2c_cmd_link_delete(cmd);
    return err == ESP_OK;
}

static void bme680_probe(void) {
    uint8_t id;
    for (uint8_t a = 0x76; a <= 0x77; ++a) {
        if (bme680_read_chip_id(a, &id)) {
            ESP_LOGI("I2C", "BME680 en 0x%02X, CHIP_ID=0x%02X (esperado 0x61)", a, id);
        } else {
            ESP_LOGW("I2C", "Sin respuesta en 0x%02X", a);
        }
    }
}



/* COMPROPBACION TEMPORAL */
static void i2c_scan(void)
{
    ESP_LOGI("I2C", "Escaneando bus I2C...");
    for (uint8_t addr = 1; addr < 0x7F; addr++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t err = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(50));
        i2c_cmd_link_delete(cmd);
        if (err == ESP_OK) {
            ESP_LOGI("I2C", "Dispositivo en 0x%02X", addr);
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}



// ---------- app_main ----------
void app_main(void)
{
	g_bme_mutex = xSemaphoreCreateMutex();

    // 1) NVS siempre primero
    ESP_ERROR_CHECK(nvs_flash_init());

    // 2) Conecta Wi-Fi y espera IP
    ESP_ERROR_CHECK(connect_wifi());
	
	// 3) Iniciar i2c y sensor BME680
	ESP_ERROR_CHECK(i2c_init_master());
	i2c_scan();
	bme680_probe();
	xTaskCreate(bme680_task, "bme680", 4096, NULL, 5, NULL);
	
    // 4) Ahora que hay IP, arranca ADC + THINGSBOARD
    ESP_ERROR_CHECK(init_adc());
    mqtt_start();
    xTaskCreate(ldr_task,     "ldr",     3072, NULL, 5, NULL);
    xTaskCreate(tb_http_task, "tb_http", 4096, NULL, 5, NULL);
    xTaskCreate(tb_mqtt_task, "tb_mqtt", 4096, NULL, 5, NULL);
}
