#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include <math.h>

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
#include "esp_rom_sys.h"
#include "esp_timer.h" 

#include "driver/gpio.h"
#include "esp_http_client.h"
#include "mqtt_client.h"
#include "esp_adc/adc_oneshot.h"

/* CALIBRAR */
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

// ---------- Config ----------
#ifndef TB_TOKEN
#define TB_TOKEN "95llmoDs26v1kc81U5qF"   // <-- TOKEN de tu Device en ThingsBoard
#endif

/*#define WIFI_SSID "SBC"         // <-- cambia si hace falta
#define WIFI_PASS "SBCwifi$"    // <-- cambia si hace falta*/

/*#define WIFI_SSID "DIGIFIBRA-RNbd"      
#define WIFI_PASS "4db4x9edU55Q"*/
/*
#define WIFI_SSID "DIGIFIBRA-sxh4"
#define WIFI_PASS "PxDYDfs4d4"*/

#define WIFI_SSID "HONOR Magic7 Pro"
#define WIFI_PASS "12345678"

#define LDR_ADC_CHANNEL   ADC_CHANNEL_6     // ADC1_CH6 -> GPIO34 (ajusta a tu cableado)
#define LDR_ATTEN         ADC_ATTEN_DB_12
#define LDR_BITWIDTH      ADC_BITWIDTH_DEFAULT

#define LDR_PERIOD_MS     300
#define PUB_PERIOD_MS     5000

/* LDR */
#define VDD_MV        3300          // Alimentación en milivoltios
#define R_FIXED_OHMS  10000   
#define LDR_A_OHMS    50000.0       // A ≈ resistencia @ 10 lux ~50k (ejemplo)
#define LDR_GAMMA     0.8

/* TyH*/
#define DHT_GPIO        GPIO_NUM_21
#define DHT_SAMPLE_MS   2000

static adc_cali_handle_t g_cali = NULL;

static volatile int g_ldr_mv = -1;
static volatile double g_ldr_ohms = 0.0;
static volatile double g_ldr_lux = 0.0;
static const char *TAG = "APP";

static volatile float g_dht_tC = -100.0f;
static volatile float g_dht_h  = -1.0f;
static volatile bool  g_dht_ok = false;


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

    // Mover esto ARRIBA, antes de empezar la conexión:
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

// ---------- ADC ----------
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

        // Log útil para ajustar A y γ:
        ESP_LOGI(TAG, "raw=%d mv=%d R=%.0fΩ lux=%.1f", raw, mv, r, lux);

        vTaskDelay(pdMS_TO_TICKS(LDR_PERIOD_MS));
    }
}
// ---------- HTTP → ThingsBoard ----------
static void tb_http_task(void *arg)
{
    char url[160];
    snprintf(url, sizeof(url), TB_HTTP_URL_FMT, TB_TOKEN);

    for (;;) {
        // --- construir payload ---
        char payload[256];
        int n = snprintf(payload, sizeof(payload),
            "{\"ldr_raw\":%d,\"mv\":%d,\"ohms\":%.0f,\"lux\":%.1f,"
            "\"tC\":%.1f,\"hum\":%.0f,\"dht_ok\":%s}",
            g_ldr_raw, g_ldr_mv, g_ldr_ohms, g_ldr_lux,
            g_dht_tC, g_dht_h, g_dht_ok ? "true" : "false");

        if (n < 0 || n >= (int)sizeof(payload)) {
            ESP_LOGW("TB_HTTP", "payload truncado (%d >= %d), se omite envío", n, (int)sizeof(payload));
            vTaskDelay(pdMS_TO_TICKS(PUB_PERIOD_MS));
            continue;
        }

        // --- configurar cliente HTTP ---
        esp_http_client_config_t cfg = {
            .url = url,
            .timeout_ms = 4000
        };
        esp_http_client_handle_t c = esp_http_client_init(&cfg);
        if (!c) {
            ESP_LOGW("TB_HTTP", "esp_http_client_init fallo");
            vTaskDelay(pdMS_TO_TICKS(PUB_PERIOD_MS));
            continue;
        }

        esp_http_client_set_method(c, HTTP_METHOD_POST);
        esp_http_client_set_header(c, "Content-Type", "application/json");

        // Usa 'n' como longitud exacta del cuerpo
        esp_http_client_set_post_field(c, payload, n);

        // --- realizar POST ---
        esp_err_t err = esp_http_client_perform(c);
        if (err != ESP_OK) {
            ESP_LOGW("TB_HTTP", "POST err=%s", esp_err_to_name(err));
        } else {
            int status = esp_http_client_get_status_code(c);
            ESP_LOGI("TB_HTTP", "POST ok status=%d len=%d", status, n);
        }

        esp_http_client_cleanup(c);
        vTaskDelay(pdMS_TO_TICKS(PUB_PERIOD_MS));
    }
}


// ---------- MQTT → ThingsBoard ----------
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
    // pequeño margen para que el cliente MQTT esté conectado
    vTaskDelay(pdMS_TO_TICKS(1500));

    for (;;) {
        // --- construir payload ---
        char payload[256];
        int n = snprintf(payload, sizeof(payload),
            "{\"ldr_raw\":%d,\"mv\":%d,\"ohms\":%.0f,\"lux\":%.1f,"
            "\"tC\":%.1f,\"hum\":%.0f,\"dht_ok\":%s}",
            g_ldr_raw, g_ldr_mv, g_ldr_ohms, g_ldr_lux,
            g_dht_tC, g_dht_h, g_dht_ok ? "true" : "false");

        if (n < 0 || n >= (int)sizeof(payload)) {
            ESP_LOGW("TB_MQTT", "payload truncado (%d >= %d), no se publica", n, (int)sizeof(payload));
            vTaskDelay(pdMS_TO_TICKS(PUB_PERIOD_MS));
            continue;
        }

        // --- publicar en ThingsBoard ---
        int msg_id = esp_mqtt_client_publish(
            g_mqtt,                        // cliente ya inicializado en mqtt_start()
            "v1/devices/me/telemetry",     // tópico ThingsBoard por defecto
            payload,                       // datos
            n,                             // longitud exacta
            1,                             // QoS 1
            0                              // retain = 0
        );

        if (msg_id == -1) {
            ESP_LOGW("TB_MQTT", "publish fallo");
        } else {
            ESP_LOGI("TB_MQTT", "publish ok id=%d len=%d", msg_id, n);
        }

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
    // Fallback sin calibración (menos preciso):
    // [Inferencia] aproximación grosera para 12 dB: ~1 mV/LSB a 12 bits en ADC1 (NO exacto).
    // Mejor evita este else y usa calibración real.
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

/* Temperatura y Humedad  */

static bool wait_level_timeout(int gpio, int level, uint32_t timeout_us)
{
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(gpio) != level) {
        if ((uint32_t)(esp_timer_get_time() - start) > timeout_us) {
            return false;
        }
    }
    return true;
}


static bool dht11_read_once(int gpio, float *out_tC, float *out_h)
{
    uint8_t data[5] = {0};

    // 1) Configurar como salida y dejar en HIGH (reposo)
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << gpio),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = 0,
        .pull_up_en = 1,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io);
    gpio_set_level(gpio, 1);
    esp_rom_delay_us(1000);  // ~1 ms de reposo

    // 2) Pulso de inicio: LOW >= 18 ms, luego HIGH ~20–40 us
    gpio_set_level(gpio, 0);
    esp_rom_delay_us(18000);  // 20 ms
    gpio_set_level(gpio, 1);
    esp_rom_delay_us(40);

    // 3) Conmutar a entrada y esperar respuesta del sensor
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = 1;       
    io.pull_down_en = 0;
    gpio_config(&io);
    esp_rom_delay_us(2);

    // Respuesta del DHT: ~80us LOW, ~80us HIGH
    if (!wait_level_timeout(gpio, 0, 2000)) return false;  // esperar LOW
    if (!wait_level_timeout(gpio, 1, 2000)) return false;  // luego HIGH

    // 4) Leer 40 bits. Cada bit: ~50us LOW + HIGH (26-28us=0 o ~70us=1)
    for (int i = 0; i < 40; ++i) {
        // tramo LOW (~50us)
        if (!wait_level_timeout(gpio, 0, 1000))  return false;
        // subida a HIGH: medimos duración del HIGH
        if (!wait_level_timeout(gpio, 1, 1000))  return false;

        int64_t t_high_start = esp_timer_get_time();
        // la vuelta a LOW marca el final del bit
        if (!wait_level_timeout(gpio, 0, 1000))  return false;
        int64_t width = esp_timer_get_time() - t_high_start;

        // umbral típico ~50us para separar 0/1
        int bit = (width > 40) ? 1 : 0;

        data[i/8] <<= 1;
        data[i/8] |= bit;
    }

    // 5) Checksum
    uint8_t sum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
    if (sum != data[4]) return false;

    // 6) Decodificación DHT11: enteros (hum = data[0], temp = data[2])
    if (out_h)  *out_h  = (float)data[0];
    if (out_tC) *out_tC = (float)data[2];

    return true;
}

static void dht_task(void *arg)
{
    /*for (;;) {
        float tC, h;*/
        /*bool ok = dht11_read_once(DHT_GPIO, &tC, &h);*/
        /*g_dht_ok = ok;*/
        /*if (dht11_read_once(DHT_GPIO, &tC, &h) == ESP_OK) {*/
            /*g_dht_tC = tC;
            g_dht_h  = h;
            ESP_LOGI("DHT11", "tC=%.1f  hum=%.0f%%", tC, h);*/
            /*ESP_LOGI(TAG, "DHT11: Temp=%.1f C, Hum=%.1f %%", tC, h);
        } else {
            ESP_LOGW("DHT11", "lectura fallida");
        }
        vTaskDelay(pdMS_TO_TICKS(DHT_SAMPLE_MS));
    }*/
    /*for (;;) {
        float tC, h;
        bool ok = dht11_read_once(DHT_GPIO, &tC, &h);
        
        g_dht_ok = ok; 
        
        if (ok) {
            g_dht_tC = tC; 
            g_dht_h  = h;  
            ESP_LOGI(TAG, "DHT11: Temp=%.1f C, Hum=%.0f %%", tC, h); 
        } else {
            
            ESP_LOGW(TAG, "DHT11: lectura fallida");
        }
        vTaskDelay(pdMS_TO_TICKS(DHT_SAMPLE_MS));
    }*/
    if (dht11_read_once(DHT_GPIO, &tC, &h)) {   // la función devuelve bool
            g_dht_ok = true;
            g_dht_tC = tC;
           g_dht_h  = h;
            ESP_LOGI(TAG, "DHT11: Temp=%.1f C, Hum=%.1f %%", tC, h);
        } else {
            g_dht_ok = false;
            ESP_LOGW("DHT11", "lectura fallida");
        }
    
}

static void dht11_test_signal(void)
{
    int gpio = DHT_GPIO;
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = 0,
        .pull_up_en = 0,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io);

    ESP_LOGI("DHT_TEST", "Enviando pulso de inicio...");
    gpio_set_level(gpio, 1);
    esp_rom_delay_us(1000);
    gpio_set_level(gpio, 0);
    esp_rom_delay_us(18000);   // mantener LOW 20 ms
    gpio_set_level(gpio, 1);
    esp_rom_delay_us(40);

    // Cambiar a entrada con pull-up
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = 1;
    gpio_config(&io);
	esp_rom_delay_us(10); 
    ESP_LOGI("DHT_TEST", "Esperando respuesta...");

    // Esperar primer LOW (~80 us)
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(gpio) == 1) {
        if (esp_timer_get_time() - start > 2000) {
            ESP_LOGW("DHT_TEST", "sin respuesta LOW");
            return;
        }
    }
    
    

    // Esperar HIGH (~80 us)
    start = esp_timer_get_time();
    while (gpio_get_level(gpio) == 0) {
        if (esp_timer_get_time() - start > 200) {
            ESP_LOGW("DHT_TEST", "sin respuesta HIGH");
            return;
        }
    }

    ESP_LOGI("DHT_TEST", "✅ DHT11 responde (señal detectada)");
}

static void dht_gpio_probe(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << DHT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = 1,    // activamos pull-up interno
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io);

    ESP_LOGI("DHT_PROBE", "Iniciando test de línea DATA (GPIO%d)", DHT_GPIO);
    ESP_LOGI("DHT_PROBE", "Mantén la resistencia de 10k entre DATA y GND por 1 segundo cuando te lo indique");

    for (int i = 0; i < 50; ++i) {
        int nivel = gpio_get_level(DHT_GPIO);
        ESP_LOGI("DHT_PROBE", "Nivel actual DATA = %d", nivel);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}



// ---------- app_main ----------
void app_main(void)
{
    // 1) NVS siempre primero
    ESP_ERROR_CHECK(nvs_flash_init());

    // 2) Conecta Wi-Fi y espera IP
    ESP_ERROR_CHECK(connect_wifi());

    // 3) Ahora que hay IP, arranca ADC + TB
    ESP_ERROR_CHECK(init_adc());
    mqtt_start();
    
    ESP_LOGI("MAIN", "Probando respuesta del DHT11...");
	dht11_test_signal();
	
	ESP_LOGI("MAIN", "Prueba de línea DATA manual");
	dht_gpio_probe();
	
	
	/*  PRUEBA DE QUE EL DHT11 FUNCIONA  */
	
	gpio_config_t io = {
	    .pin_bit_mask = 1ULL << DHT_GPIO,
	    .mode = GPIO_MODE_OUTPUT,
	    .pull_up_en = 0,       
	    .pull_down_en = 0,
	    .intr_type = GPIO_INTR_DISABLE
	};
	gpio_config(&io);
	
	// Fuerza LOW 500 ms y lee
	gpio_set_level(DHT_GPIO, 0);
	vTaskDelay(pdMS_TO_TICKS(500));
	int lvl_low = gpio_get_level(DHT_GPIO);
	
	// Fuerza HIGH 500 ms y lee
	gpio_set_level(DHT_GPIO, 1);
	vTaskDelay(pdMS_TO_TICKS(500));
	int lvl_high = gpio_get_level(DHT_GPIO);
	
	ESP_LOGI("DHT_PINTEST", "Leido estando LOW=%d HIGH=%d", lvl_low, lvl_high);
	
	// Devuelve a entrada SIN pull-ups internos (los activaremos más tarde)
	io.mode = GPIO_MODE_INPUT;
	io.pull_up_en = 1;
	io.pull_down_en = 0;
	gpio_config(&io);


	xTaskCreatePinnedToCore(dht_task, "dht11", 3072, NULL, 9, NULL, 0);
	
    xTaskCreate(ldr_task,     "ldr",     3072, NULL, 5, NULL);
    xTaskCreate(tb_http_task, "tb_http", 4096, NULL, 5, NULL);
    xTaskCreate(tb_mqtt_task, "tb_mqtt", 4096, NULL, 5, NULL);
}
