#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <errno.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "driver/ledc.h"
#include "hal/gpio_types.h"
#include "esp_err.h"
#include "esp_netif.h"
#include "nvs_flash.h"
// ====================== 配置区 ======================
#define ESC_GPIO        GPIO_NUM_13
#define SERVO_GPIO      GPIO_NUM_14

#define LEDC_MODE       LEDC_LOW_SPEED_MODE
#define LEDC_TIMER_ESC  LEDC_TIMER_0
#define LEDC_CH_ESC     LEDC_CHANNEL_0
#define LEDC_TIMER_SV   LEDC_TIMER_1
#define LEDC_CH_SV      LEDC_CHANNEL_1
#define PWM_FREQ        50
#define PERIOD_US       20000   // 20ms

// 电调脉宽：1000(倒满) 1500中位 2000前满
#define ESC_US_MIN      1000
#define ESC_US_MID      1500
#define ESC_US_MAX      2000

// 低速模式油门比例：0.30 = 最大前进/后退脉宽偏移量的30%
#define ESC_LOW_SPEED_SCALE 0.30f
// 舵机脉宽
#define SV_US_MIN       700
#define SV_US_MID       1500
#define SV_US_MAX       2300

#define AP_SSID         "ESP32_RC_CAR"
#define AP_PASS         "12345678"

static uint16_t g_esc_us   = ESC_US_MID;
static uint16_t g_servo_us = SV_US_MID;

typedef enum {
    SPEED_MODE_LOW = 0,
    SPEED_MODE_HIGH = 1
} speed_mode_t;
static volatile speed_mode_t g_speed_mode = SPEED_MODE_LOW;

// ====================== 固件安全保护 ======================

// 控制请求超时时间：500ms
#define CONTROL_TIMEOUT_MS 500

// 看门狗检查间隔：50ms
#define WATCHDOG_INTERVAL_MS 50

// 最近一次有效控制请求的时间
static volatile TickType_t g_last_control_tick = 0;

// 失联保护是否已经触发
static volatile bool g_failsafe_active = false;

// 控制状态访问锁
static portMUX_TYPE g_control_mux = portMUX_INITIALIZER_UNLOCKED;

// 网页HTML
static const char *html_index = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
<meta charset="UTF-8">
<style>
* {
    touch-action: none;
    margin: 0;
    padding: 0;
    box-sizing: border-box;
    -webkit-user-select: none;
    user-select: none;
}
html, body {
    width: 100%;
    height: 100%;
    overflow: hidden;
    background: #111;
    color: #fff;
    font-family: Arial, sans-serif;
}
.box {
    display: flex;
    height: 100dvh;
    width: 100%;
}
.joy {
    flex: 1;
    min-width: 0;
    display: flex;
    align-items: center;
    justify-content: center;
}
.jpad {
    width: min(42vw, 240px);
    height: min(42vw, 240px);
    max-width: 240px;
    max-height: 240px;
    min-width: 150px;
    min-height: 150px;
    border-radius: 50%;
    background: #292d33;
    position: relative;
    border: 3px solid #555;
    box-shadow: inset 0 0 0 2px #202328;
}
.knob {
    width: 38%;
    height: 38%;
    border-radius: 50%;
    background: #00aaff;
    border: 3px solid #8bdcff;
    box-shadow: 0 3px 12px #0009;
    position: absolute;
    left: 50%;
    top: 50%;
    transform: translate(-50%, -50%);
    transition: background .12s;
}
.jpad.active .knob {
    background: #0088cc;
}
.label {
    position: absolute;
    top: calc(100% + 18px);
    width: 100%;
    text-align: center;
    color: #aaa;
    font-size: 14px;
}
.topbar {
    position: fixed;
    top: max(10px, env(safe-area-inset-top));
    left: 0;
    right: 0;
    display: flex;
    justify-content: center;
    gap: 8px;
    z-index: 10;
    pointer-events: auto;
}
.mode-btn {
    min-width: 112px;
    padding: 10px 18px;
    border: 1px solid #666;
    border-radius: 20px;
    background: #292d33;
    color: #ddd;
    font-size: 14px;
    touch-action: manipulation;
}
.mode-btn.active {
    background: #075d86;
    border-color: #00aaff;
    color: #fff;
}
.status {
    position: fixed;
    left: 0;
    right: 0;
    bottom: 12px;
    text-align: center;
    color: #888;
    font-size: 12px;
    pointer-events: none;
}
</style>
</head>
<body>
<div class="topbar">
    <button class="mode-btn active" id="lowMode" type="button">低速模式</button>
    <button class="mode-btn" id="highMode" type="button">高速模式</button>
</div>
<div class="box">
    <div class="joy">
        <div class="jpad" id="joy1">
            <div class="knob" id="k1"></div>
            <div class="label">油门 / 松手回中</div>
        </div>
    </div>
    <div class="joy">
        <div class="jpad" id="joy2">
            <div class="knob" id="k2"></div>
            <div class="label">转向 / 松手回中</div>
        </div>
    </div>
</div>
<div class="status" id="status">连接控制器中</div>
<script>
const j1 = document.getElementById('joy1');
const k1 = document.getElementById('k1');
const j2 = document.getElementById('joy2');
const k2 = document.getElementById('k2');
const statusEl = document.getElementById('status');
const lowModeBtn = document.getElementById('lowMode');
const highModeBtn = document.getElementById('highMode');

// 当前控制值
let escValue = 0;
let servoValue = 0;
let speedMode = 'low';

// 请求状态
let controlBusy = false;
let controlDirty = true;

// 临时网页端舵机限制
const SERVO_LIMIT = 0.6;

// 更新油门
function setEsc(value) {
    escValue = Math.max(-1, Math.min(1, value));
    controlDirty = true;
}

// 更新转向
function setServo(value) {
    servoValue = Math.max(
        -SERVO_LIMIT,
        Math.min(SERVO_LIMIT, value)
    );
    controlDirty = true;
}

// 统一发送两路控制值
async function sendControl() {
    if (controlBusy) return;

    controlBusy = true;
    controlDirty = false;

    const v = escValue.toFixed(3);
    const s = servoValue.toFixed(3);
    const m = speedMode;

    try {
        const response = await fetch(
            `/control?v=${v}&s=${s}&m=${m}&t=${Date.now()}`,
            {
                method: 'GET',
                cache: 'no-store',
                signal: AbortSignal.timeout(500)
            }
        );

        if (!response.ok) {
            controlDirty = true;
            statusEl.textContent = '控制器响应异常';
        } else {
            statusEl.textContent = '控制器已连接';
        }
    } catch (error) {
        controlDirty = true;
        statusEl.textContent = '连接中断';
    } finally {
        controlBusy = false;
    }
}

// 切换速度模式：切换瞬间先让油门回中，避免模式切换时突变
function selectSpeedMode(mode) {
    if (mode !== 'low' && mode !== 'high') return;
    speedMode = mode;
    escValue = 0;
    controlDirty = true;
    lowModeBtn.classList.toggle('active', mode === 'low');
    highModeBtn.classList.toggle('active', mode === 'high');
    statusEl.textContent = mode === 'low' ? '低速模式' : '高速模式';
}
lowModeBtn.addEventListener('click', () => selectSpeedMode('low'));
highModeBtn.addEventListener('click', () => selectSpeedMode('high'));

// 每50ms发送一次控制心跳，避免看门狗把静止摇杆误判为断联
setInterval(sendControl, 50);

// 摇杆绑定
function bind(joy, knob, callback) {
    let activePointer = null;

    function reset(sendCenter = true) {
        knob.style.left = '50%';
        knob.style.top = '50%';
        joy.classList.remove('active');

        if (sendCenter) callback(0, 0);
    }

    function move(e) {
        if (activePointer !== e.pointerId) return;

        const r = joy.getBoundingClientRect();

        const dx0 = e.clientX - (r.left + r.width / 2);
        const dy0 = e.clientY - (r.top + r.height / 2);

        const knobRadius = knob.getBoundingClientRect().width / 2;
        const maxR = Math.min(r.width, r.height) / 2
                   - knobRadius - 3;

        if (maxR <= 0) return;

        let dx = dx0;
        let dy = dy0;

        const distance = Math.hypot(dx, dy);

        if (distance > maxR && distance > 0) {
            dx = dx / distance * maxR;
            dy = dy / distance * maxR;
        }

        knob.style.left = `calc(50% + ${dx}px)`;
        knob.style.top = `calc(50% + ${dy}px)`;

        callback(dx / maxR, dy / maxR);
    }

    function end(e) {
        if (activePointer !== e.pointerId) return;

        activePointer = null;
        reset(true);
    }

    joy.addEventListener('pointerdown', e => {
        e.preventDefault();

        if (activePointer !== null) return;

        activePointer = e.pointerId;
        joy.classList.add('active');

        try {
            joy.setPointerCapture(e.pointerId);
        } catch (_) {}

        move(e);
    });

    joy.addEventListener('pointermove', move);
    joy.addEventListener('pointerup', end);
    joy.addEventListener('pointercancel', end);
    joy.addEventListener('lostpointercapture', end);

    return () => {
        if (activePointer !== null) {
            activePointer = null;
            reset(true);
        }
    };
}

// 左摇杆：油门
const resetEsc = bind(j1, k1, (x, y) => {
    setEsc(-y);
});

// 右摇杆：转向
const resetServo = bind(j2, k2, (x, y) => {
    setServo(-x);
});

// 全部回中
function resetAll() {
    resetEsc();
    resetServo();
}

window.addEventListener('blur', resetAll);

document.addEventListener('visibilitychange', () => {
    if (document.hidden) resetAll();
});

window.addEventListener('pagehide', resetAll);

// 初始回中
setEsc(0);
setServo(0);
</script>

</body>
</html>
)HTML";


// ====================== LEDC 工具函数 ======================
static uint32_t us2duty(uint16_t us)
{
    // 14 位分辨率：满量程 16383
    // PWM 周期 20000 us，频率 50 Hz
    return (uint32_t)(((uint64_t)us * 16384ULL)
                      / PERIOD_US);
}

static void ledc_init_all(void)
{
    // 定时器0：电调
    ledc_timer_config_t t0 = {
        .speed_mode = LEDC_MODE,
        .timer_num  = LEDC_TIMER_ESC,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .freq_hz    = PWM_FREQ,
        .clk_cfg    = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t0));

    // 定时器1：舵机
    ledc_timer_config_t t1 = {
        .speed_mode = LEDC_MODE,
        .timer_num  = LEDC_TIMER_SV,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .freq_hz    = PWM_FREQ,
        .clk_cfg    = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t1));

    // ESC通道
    ledc_channel_config_t ch_esc = {
        .gpio_num   = ESC_GPIO,
        .speed_mode = LEDC_MODE,
        .channel    = LEDC_CH_ESC,
        .timer_sel  = LEDC_TIMER_ESC,
        .duty       = us2duty(ESC_US_MID),
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_esc));

    // 舵机通道
    ledc_channel_config_t ch_sv = {
        .gpio_num   = SERVO_GPIO,
        .speed_mode = LEDC_MODE,
        .channel    = LEDC_CH_SV,
        .timer_sel  = LEDC_TIMER_SV,
        .duty       = us2duty(SV_US_MID),
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_sv));
}

static void set_esc_us(uint16_t us)
{
    if(us < ESC_US_MIN) us = ESC_US_MIN;
    if(us > ESC_US_MAX) us = ESC_US_MAX;
    g_esc_us = us;
    ledc_set_duty(LEDC_MODE, LEDC_CH_ESC, us2duty(us));
    ledc_update_duty(LEDC_MODE, LEDC_CH_ESC);
}

static void set_servo_us(uint16_t us)
{
    if(us < SV_US_MIN) us = SV_US_MIN;
    if(us > SV_US_MAX) us = SV_US_MAX;
    g_servo_us = us;
    ledc_set_duty(LEDC_MODE, LEDC_CH_SV, us2duty(us));
    ledc_update_duty(LEDC_MODE, LEDC_CH_SV);
}

// ====================== HTTP Handler ======================
static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, html_index, strlen(html_index));
    return ESP_OK;
}

static esp_err_t servo_handler(httpd_req_t *req)
{
    char buf[64];
    int ret = httpd_req_get_url_query_str(req, buf, sizeof(buf));
    if(ret == ESP_OK) {
        char val[16];
        if(httpd_query_key_value(buf, "s", val, sizeof(val)) == ESP_OK) {
            float s = atof(val);
            int pulse = SV_US_MID + (s * (SV_US_MAX - SV_US_MID));
            set_servo_us(pulse);
        }
    }
    httpd_resp_send(req, "ok", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

// ====================== 控制失联保护 ======================

static void control_watchdog_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(WATCHDOG_INTERVAL_MS));

        TickType_t now = xTaskGetTickCount();
        bool trigger_failsafe = false;

        portENTER_CRITICAL(&g_control_mux);
        if (!g_failsafe_active &&
            (TickType_t)(now - g_last_control_tick) >
            pdMS_TO_TICKS(CONTROL_TIMEOUT_MS)) {
            g_failsafe_active = true;
            trigger_failsafe = true;
        }
        portEXIT_CRITICAL(&g_control_mux);

        if (trigger_failsafe) {
            set_esc_us(ESC_US_MID);
            printf("[SAFETY] Control timeout! ESC neutral; waiting for valid control.\n");
        }
    }
}

static esp_err_t control_handler(httpd_req_t *req)
{
    char buf[128];
    char val_v[16];
    char val_s[16];
    char val_m[8];

    if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing query");
        return ESP_OK;
    }
    if (httpd_query_key_value(buf, "v", val_v, sizeof(val_v)) != ESP_OK ||
        httpd_query_key_value(buf, "s", val_s, sizeof(val_s)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing control values");
        return ESP_OK;
    }

    float v = strtof(val_v, NULL);
    float s = strtof(val_s, NULL);
    if (!isfinite(v) || !isfinite(s) ||
        v < -1.0f || v > 1.0f || s < -1.0f || s > 1.0f) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid values");
        return ESP_OK;
    }

    // 模式参数缺省时沿用当前模式，兼容旧版网页请求
    speed_mode_t requested_mode = g_speed_mode;
    if (httpd_query_key_value(buf, "m", val_m, sizeof(val_m)) == ESP_OK) {
        if (strcmp(val_m, "low") == 0) requested_mode = SPEED_MODE_LOW;
        else if (strcmp(val_m, "high") == 0) requested_mode = SPEED_MODE_HIGH;
        else {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid speed mode");
            return ESP_OK;
        }
    }

    // 低速模式在 ESP32 端限幅，网页端不能绕过该限制
    float limited_v = v;
    if (requested_mode == SPEED_MODE_LOW) {
        limited_v *= ESC_LOW_SPEED_SCALE;
    }

    int esc_pulse = ESC_US_MID + (int)(limited_v * (ESC_US_MAX - ESC_US_MID));
    // 与网页现有 SERVO_LIMIT=0.6 保持一致，避免异常请求打满舵角
    if (s < -0.6f) s = -0.6f;
    if (s >  0.6f) s =  0.6f;
    int servo_pulse = SV_US_MID + (int)(s * (SV_US_MAX - SV_US_MID));

    // 有效控制请求刷新看门狗；失联后收到新请求才解除失联状态
    portENTER_CRITICAL(&g_control_mux);
    g_last_control_tick = xTaskGetTickCount();
    g_failsafe_active = false;
    g_speed_mode = requested_mode;
    portEXIT_CRITICAL(&g_control_mux);

    set_servo_us((uint16_t)servo_pulse);
    set_esc_us((uint16_t)esc_pulse);

    httpd_resp_send(req, "ok", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static httpd_handle_t start_webserver(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 8192;
    cfg.max_open_sockets = 7;
    cfg.backlog_conn = 5;
    cfg.lru_purge_enable = true;

    httpd_handle_t server = NULL;

    ESP_ERROR_CHECK(httpd_start(&server, &cfg));

    // 首页
    httpd_uri_t uri_root = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_handler,
        .user_ctx = NULL
    };

    // 原舵机接口
    httpd_uri_t uri_sv = {
        .uri = "/servo",
        .method = HTTP_GET,
        .handler = servo_handler,
        .user_ctx = NULL
    };

    // 新的双通道控制接口
    httpd_uri_t uri_control = {
        .uri = "/control",
        .method = HTTP_GET,
        .handler = control_handler,
        .user_ctx = NULL
    };

    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &uri_root));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &uri_sv));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &uri_control));

    return server;
}

// ====================== WiFi AP ======================
static void wifi_ap_start(void)
{
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
printf("[WIFI] esp_wifi_init returned: %s (0x%x)\n",
       esp_err_to_name(err), (unsigned int)err);
fflush(stdout);

if (err != ESP_OK) {
    return;
}
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    wifi_config_t ap_cfg = {
        .ap = {
            .ssid = AP_SSID,
            .password = AP_PASS,
            .ssid_len = strlen(AP_SSID),
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK
        },
    };
    if(strlen(AP_PASS) == 0) ap_cfg.ap.authmode = WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    esp_netif_ip_info_t ip;
    esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_AP_DEF"), &ip);
    printf("AP Started, IP: " IPSTR "\n", IP2STR(&ip.ip));
}

void app_main(void)
{
      // 初始化 NVS，供 Wi-Fi 驱动使用
    esp_err_t ret = nvs_flash_init();

    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }

    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    ledc_init_all();

    // 上电固定中位，防止飞车
    set_esc_us(ESC_US_MID);
    set_servo_us(SV_US_MID);



    printf("LEDC initialized, output at neutral.\n");

    // 等待电调接收中位信号
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 初始化控制超时计时
    g_last_control_tick = xTaskGetTickCount();
    g_failsafe_active = true;  // 收到首个有效控制请求前保持停车
    g_speed_mode = SPEED_MODE_LOW;

    // 启动控制失联保护任务
    BaseType_t task_ret = xTaskCreate(
    control_watchdog_task,
    "control_watchdog",
    2048,
    NULL,
    5,
    NULL
    );

    if (task_ret != pdPASS) {
    printf("[SAFETY] Failed to create watchdog task\n");
    ESP_ERROR_CHECK(ESP_FAIL);
    }

    printf("[SAFETY] Control watchdog started.\n");

    vTaskDelay(pdMS_TO_TICKS(2000));
    printf("LEDC ready, mid pulse output\n");

    wifi_ap_start();
    start_webserver();

    printf("Web server running\n");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    printf("[DEBUG] 1. app_main entered\n");
    fflush(stdout);

    printf("[DEBUG] 2. before netif init\n");
    fflush(stdout);
    ESP_ERROR_CHECK(esp_netif_init());

    printf("[DEBUG] 3. before event loop\n");
    fflush(stdout);
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    printf("[DEBUG] 4. before create AP netif\n");
    fflush(stdout);
    esp_netif_create_default_wifi_ap();

    printf("[DEBUG] 5. before LEDC init\n");
    fflush(stdout);
    ledc_init_all();

    printf("[DEBUG] 6. before ESC/servo center\n");
    fflush(stdout);
    set_esc_us(ESC_US_MID);
    set_servo_us(SV_US_MID);

    printf("[DEBUG] 7. waiting 2 seconds\n");
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(2000));

    printf("[DEBUG] 8. LEDC ready\n");
    fflush(stdout);

    printf("[DEBUG] 9. before wifi_ap_start\n");
    fflush(stdout);
    wifi_ap_start();

    printf("[DEBUG] 10. before start_webserver\n");
    fflush(stdout);
    start_webserver();

    printf("[DEBUG] 11. Web server running\n");
    fflush(stdout);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}