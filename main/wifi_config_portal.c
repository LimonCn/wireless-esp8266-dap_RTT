#include "main/wifi_config_portal.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"


static const char *TAG = "WIFI_PORTAL";
static EventGroupHandle_t s_wifi_ev;
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

static char s_current_ip[20] = "0.0.0.0";
static char s_saved_ssid[32] = "";

// HTML-страница с выпадающим списком найденных сетей (JSON /scan)
static const char INDEX_HTML[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>Wireless-DAP Wi-Fi</title>"
"<style>"
"body{font-family:sans-serif;background:#0f172a;color:#f8fafc;display:flex;justify-content:center;padding:20px}"
".card{background:#1e293b;padding:24px;border-radius:12px;width:100%;max-width:380px;box-shadow:0 10px 25px rgba(0,0,0,.35)}"
"h2{margin-top:0;color:#38bdf8;font-size:20px}"
"label{display:block;margin:12px 0 4px;font-size:14px;color:#94a3b8}"
"select,input{width:100%;box-sizing:border-box;padding:10px;border-radius:8px;border:1px solid #334155;background:#0f172a;color:#fff;font-size:15px}"
"button{width:100%;margin-top:16px;padding:12px;border:none;border-radius:8px;background:#0284c7;color:#fff;font-size:16px;font-weight:bold;cursor:pointer}"
"button.sec{background:#334155;margin-top:8px;font-size:14px;padding:8px}"
"</style></head><body><div class='card'>"
"<h2>Wireless-DAP Wi-Fi Setup</h2>"
"<label>Найденные сети (2.4 ГГц)</label>"
"<select id='nets' onchange=\"document.getElementById('ssid').value=this.value\">"
"<option value=''>Нажмите 'Сканировать сети'...</option></select>"
"<button type='button' class='sec' onclick='scanNets()'>Сканировать сети</button>"
"<form method='POST' action='/save'>"
"<label>Имя сети Wi-Fi (SSID)</label>"
"<input id='ssid' name='ssid' maxlength='31' required placeholder='Введите или выберите выше'>"
"<label>Пароль (минимум 8 символов)</label>"
"<input name='pass' type='password' maxlength='63' placeholder='********'>"
"<button type='submit'>Сохранить и перезагрузить</button>"
"</form></div>"
"<script>"
"function scanNets(){"
"var s=document.getElementById('nets');s.innerHTML='<option>Поиск сетей...</option>';"
"fetch('/scan').then(r=>r.json()).then(arr=>{"
"s.innerHTML='<option value=\"\">-- Выберите сеть --</option>';"
"arr.forEach(n=>{var o=document.createElement('option');o.value=n.ssid;o.text=n.ssid+' ('+n.rssi+' dBm)';s.appendChild(o);});"
"}).catch(()=>{s.innerHTML='<option>Ошибка сканирования</option>';});"
"}"
"window.onload=scanNets;"
"</script></body></html>";

static void save_wifi_nvs(const char *ssid, const char *pass) {
    nvs_handle_t nvs;
    if (nvs_open("wifi_cfg", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_str(nvs, "ssid", ssid);
        nvs_set_str(nvs, "pass", pass);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}

static void url_decode(char *dst, const char *src, size_t dst_size) {
    size_t i = 0, j = 0;
    while (src[i] && j + 1 < dst_size) {
        if (src[i] == '+') {
            dst[j++] = ' ';
            i++;
        } else if (src[i] == '%' && src[i + 1] && src[i + 2]) {
            char hex[3] = { src[i + 1], src[i + 2], 0 };
            dst[j++] = (char)strtol(hex, NULL, 16);
            i += 3;
        } else {
            dst[j++] = src[i++];
        }
    }
    dst[j] = '\0';
}

static esp_err_t root_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

// Обработчик /scan: возвращает JSON-список точек доступа поблизости
static esp_err_t scan_get_handler(httpd_req_t *req) {
    wifi_scan_config_t scan_cfg = { .show_hidden = false };
    esp_wifi_scan_start(&scan_cfg, true);

    uint16_t ap_count = 0;
    esp_wifi_scan_get_ap_num(&ap_count);
    if (ap_count > 15) ap_count = 15;

    wifi_ap_record_t *ap_list = calloc(ap_count ? ap_count : 1, sizeof(wifi_ap_record_t));
    if (ap_count > 0 && ap_list) {
        esp_wifi_scan_get_ap_records(&ap_count, ap_list);
    }

    char *json = malloc(1536);
    if (!json) {
        free(ap_list);
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    int pos = 0;
    pos += snprintf(json + pos, 1536 - pos, "[");
    bool first = true;
    for (int i = 0; i < ap_count; i++) {
        if (ap_list[i].ssid[0] == 0) continue;
        char safe_ssid[64] = {0};
        int k = 0;
        for (int c = 0; ap_list[i].ssid[c] && k < 60; c++) {
            if (ap_list[i].ssid[c] == '"' || ap_list[i].ssid[c] == '\\') safe_ssid[k++] = '\\';
            safe_ssid[k++] = (char)ap_list[i].ssid[c];
        }
        pos += snprintf(json + pos, 1536 - pos, "%s{\"ssid\":\"%s\",\"rssi\":%d}",
                        first ? "" : ",", safe_ssid, ap_list[i].rssi);
        first = false;
        if (pos > 1400) break;
    }
    snprintf(json + pos, 1536 - pos, "]");

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);

    free(json);
    free(ap_list);
    return ESP_OK;
}

static esp_err_t save_post_handler(httpd_req_t *req) {
    char buf[256] = {0};
    int len = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (len <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    char raw_ssid[64] = {0}, raw_pass[128] = {0};
    char ssid[32] = {0}, pass[64] = {0};

    httpd_query_key_value(buf, "ssid", raw_ssid, sizeof(raw_ssid));
    httpd_query_key_value(buf, "pass", raw_pass, sizeof(raw_pass));
    url_decode(ssid, raw_ssid, sizeof(ssid));
    url_decode(pass, raw_pass, sizeof(pass));

    save_wifi_nvs(ssid, pass);

    const char *ok_page =
        "<html><head><meta charset='utf-8'></head><body style='background:#0f172a;color:#38bdf8;font-family:sans-serif;text-align:center;padding:40px'>"
        "<h2>Сохранено! Перезагружаю отладчик...</h2></body></html>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_send(req, ok_page, HTTPD_RESP_USE_STRLEN);

    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
    return ESP_OK;
}

static void start_config_webserver(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t root_uri = { .uri = "/", .method = HTTP_GET, .handler = root_get_handler };
        httpd_uri_t scan_uri = { .uri = "/scan", .method = HTTP_GET, .handler = scan_get_handler };
        httpd_uri_t save_uri = { .uri = "/save", .method = HTTP_POST, .handler = save_post_handler };
        httpd_register_uri_handler(server, &root_uri);
        httpd_register_uri_handler(server, &scan_uri);
        httpd_register_uri_handler(server, &save_uri);
    }
}

// === CLI-КОНСОЛЬ ЧЕРЕЗ COM-ПОРТ (stdin/stdout) ===
static void wifi_cli_task(void *arg) {
    // Устанавливаем аппаратный драйвер USB-Serial/JTAG для приёма байтов от ПК
    usb_serial_jtag_driver_config_t usb_cfg = {
        .rx_buffer_size = 256,
        .tx_buffer_size = 256,
    };
    usb_serial_jtag_driver_install(&usb_cfg);

    char line[128];
    int idx = 0;
    const char *banner = "\r\n[CLI] Ready. Commands: wifi <ssid> <pass> | status | portal | reboot\r\n> ";
    usb_serial_jtag_write_bytes((const uint8_t *)banner, strlen(banner), pdMS_TO_TICKS(100));

    while (1) {
        uint8_t ch;
        // Читаем по 1 байту напрямую из буфера USB-JTAG
        int len = usb_serial_jtag_read_bytes(&ch, 1, pdMS_TO_TICKS(50));
        if (len <= 0) continue;

        if (ch == '\r' || ch == '\n') {
            if (idx == 0) continue;
            line[idx] = '\0';
            idx = 0;
            usb_serial_jtag_write_bytes((const uint8_t *)"\r\n", 2, pdMS_TO_TICKS(50));

            if (strncmp(line, "wifi ", 5) == 0) {
                char *p = line + 5;
                while (*p == ' ') p++;
                char *space = strchr(p, ' ');
                if (space) {
                    *space = '\0';
                    char *pass = space + 1;
                    while (*pass == ' ') pass++;
                    save_wifi_nvs(p, pass);
                } else {
                    save_wifi_nvs(p, "");
                }
                char msg[96];
                int n = snprintf(msg, sizeof(msg), "[CLI] Saved SSID='%s'. Rebooting...\r\n", p);
                usb_serial_jtag_write_bytes((const uint8_t *)msg, n, pdMS_TO_TICKS(100));
                vTaskDelay(pdMS_TO_TICKS(500));
                esp_restart();
            } else if (strcmp(line, "status") == 0) {
                char msg[96];
                int n = snprintf(msg, sizeof(msg), "[CLI] Saved SSID: '%s' | IP: %s\r\n> ", s_saved_ssid, s_current_ip);
                usb_serial_jtag_write_bytes((const uint8_t *)msg, n, pdMS_TO_TICKS(100));
            } else if (strcmp(line, "portal") == 0) {
                const char *msg = "[CLI] Starting Web Portal...\r\n";
                usb_serial_jtag_write_bytes((const uint8_t *)msg, strlen(msg), pdMS_TO_TICKS(100));
                save_wifi_nvs("", "");
                vTaskDelay(pdMS_TO_TICKS(300));
                esp_restart();
            } else if (strcmp(line, "reboot") == 0) {
                esp_restart();
            } else {
                const char *msg = "[CLI] Unknown command.\r\n> ";
                usb_serial_jtag_write_bytes((const uint8_t *)msg, strlen(msg), pdMS_TO_TICKS(100));
            }
        } else if (ch == 8 || ch == 127) { // Backspace
            if (idx > 0) {
                idx--;
                usb_serial_jtag_write_bytes((const uint8_t *)"\b \b", 3, pdMS_TO_TICKS(50));
            }
        } else if (idx + 1 < sizeof(line) && isprint(ch)) {
            line[idx++] = (char)ch;
            // Мгновенно возвращаем символ обратно в Tera Term (эхо)
            usb_serial_jtag_write_bytes(&ch, 1, pdMS_TO_TICKS(50));
        }
    }
}


static int s_retry_num = 0;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < 5) {
            s_retry_num++;
            esp_wifi_connect();
        } else {
            xEventGroupSetBits(s_wifi_ev, WIFI_FAIL_BIT);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        snprintf(s_current_ip, sizeof(s_current_ip), IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "Connected! IP: %s", s_current_ip);
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_ev, WIFI_CONNECTED_BIT);
    }
}

static void start_ap_mode(void) {
    ESP_LOGW(TAG, "Starting Setup AP: Wireless-DAP-Setup (192.168.4.1)");
    esp_wifi_stop();
    esp_wifi_set_mode(WIFI_MODE_APSTA);

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid = "Wireless-DAP-Setup",
            .ssid_len = 18,
            .channel = 1,
            .password = "12345678",
            .max_connection = 2,
            .authmode = WIFI_AUTH_WPA2_PSK
        }
    };
    esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
    esp_wifi_start();
    start_config_webserver();
}

void wifi_portal_init(void) {
    s_wifi_ev = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    xTaskCreate(wifi_cli_task, "wifi_cli", 3072, NULL, 3, NULL);

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << GPIO_NUM_9),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io_conf);

    char pass[64] = {0};
    bool has_saved = false;

    nvs_handle_t nvs;
    if (nvs_open("wifi_cfg", NVS_READONLY, &nvs) == ESP_OK) {
        size_t s_len = sizeof(s_saved_ssid), p_len = sizeof(pass);
        if (nvs_get_str(nvs, "ssid", s_saved_ssid, &s_len) == ESP_OK && strlen(s_saved_ssid) > 0) {
            nvs_get_str(nvs, "pass", pass, &p_len);
            has_saved = true;
        }
        nvs_close(nvs);
    }

    if (gpio_get_level(GPIO_NUM_9) == 0 || !has_saved) {
        start_ap_mode();
        return;
    }

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t sta_cfg = {0};
    strncpy((char *)sta_cfg.sta.ssid, s_saved_ssid, sizeof(sta_cfg.sta.ssid));
    strncpy((char *)sta_cfg.sta.password, pass, sizeof(sta_cfg.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    EventBits_t bits = xEventGroupWaitBits(s_wifi_ev, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(10000));
    if (!(bits & WIFI_CONNECTED_BIT)) {
        start_ap_mode();
    }
}
