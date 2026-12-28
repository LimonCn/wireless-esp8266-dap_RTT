#include "main/wifi_config_portal.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "main/swd_flasher.h"
#include "main/rtt_telnet.h"



static const char *TAG = "WIFI_PORTAL";
#define BOOT_BTN_GPIO       GPIO_NUM_9
#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_FAIL_BIT       BIT1

static EventGroupHandle_t s_wifi_ev;
static int s_retry_num = 0;
static char s_saved_ssid[33] = {0};
static char s_saved_pass[65] = {0};
static char s_current_ip[20] = "192.168.4.1";
static bool s_is_ap_mode = false;
static const char INDEX_HTML[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>Wireless DAP (ESP32-C3)</title>"
"<style>"
"body{font-family:Arial,sans-serif;max-width:520px;margin:20px auto;padding:0 14px;background:#121417;color:#e6edf3}"
".card{background:#1c2128;padding:18px;border-radius:10px;border:1px solid #30363d;margin-bottom:16px}"
"h2{margin:0 0 12px 0;font-size:18px;color:#58a6ff}"
"label{display:block;margin:10px 0 4px;font-size:13px;color:#8b949e}"
"input,select,button{width:100%;padding:9px;border-radius:6px;border:1px solid #30363d;background:#0d1117;color:#fff;box-sizing:border-box;font-size:14px}"
"button{background:#238636;border:none;font-weight:bold;margin-top:12px;cursor:pointer}"
"button:hover{background:#2ea043}"
".btn-sec{background:#1f6feb;margin-top:6px}"
".btn-sec:hover{background:#388bfd}"
".btn-warn{background:#9e6a03;margin-top:6px}"
".btn-warn:hover{background:#bb8009}"
".row{display:flex;gap:8px}"
"table{width:100%;border-collapse:collapse;font-size:13px;margin-top:6px}"
"th,td{border:1px solid #30363d;padding:6px 8px;text-align:left}"
"th{background:#161b22;color:#8b949e}"
".badge{display:inline-block;padding:2px 6px;border-radius:4px;background:#1f6feb;font-size:12px;font-weight:bold}"
"#ota_st,#swd_st{margin-top:10px;font-size:13px;color:#58a6ff}"
"</style></head><body>"

"<div class='card'>"
"<h2>1. Настройка Wi-Fi</h2>"
"<button type='button' class='btn-sec' onclick='scan()'>Сканировать эфир 2.4 ГГц</button>"
"<label>Найденные сети:</label>"
"<select id='nets' onchange=\"document.getElementById('ssid').value=this.value\"><option value=''>-- Нажмите Сканировать --</option></select>"
"<form method='POST' action='/save'>"
"<label>Имя сети (SSID):</label><input id='ssid' name='ssid' required maxlength='32' placeholder='Введите SSID'>"
"<label>Пароль:</label><input type='password' name='pass' maxlength='64' placeholder='Минимум 8 символов'>"
"<button type='submit'>Сохранить в NVS и перезагрузить</button>"
"</form></div>"

"<div class='card'>"
"<h2>2. Обновление прошивки отладчика (Web OTA)</h2>"
"<p style='font-size:13px;color:#8b949e;margin:0 0 10px'>Выберите скомпилированный файл приложения (<b>wireless_esp_dap_app.bin</b>, не full.bin):</p>"
"<input type='file' id='fw' accept='.bin'>"
"<button type='button' class='btn-sec' onclick='uploadOTA()'>Загрузить и обновить отладчик</button>"
"<div id='ota_st'></div>"
"</div>"

"<div class='card'>"
"<h2>3. Диагностика и прошивка МК по SWD</h2>"
"<div class='row'>"
"<button type='button' class='btn-sec' onclick='probeSwd()'>Опросить МК по SWD</button>"
"<button type='button' class='btn-warn' onclick='resetSwd()'>Сбросить МК (nRESET)</button>"
"</div>"
"<div id='swd_id' style='margin:6px 0;font-size:13px'></div>"
"<label>Семейство микроконтроллера:</label>"
"<select id='prof'>"
"<option value='0'>STM32F1 / GD32F1 / APM32 / HK32 / AT32 (до 128 КБ, 16-bit)</option>"
"<option value='1'>STM32F1-F3 / GD32F1-F3 / APM32 / AT32 (256-512 КБ, 16-bit)</option>"
"<option value='2'>Nationstech N32G45x / N32G43x / N32L40x (32-bit)</option>"
"</select>"
"<label>Файл прошивки целевого МК (.bin, адрес 0x08000000):</label>"
"<input type='file' id='tfw' accept='.bin'>"
"<button type='button' onclick='flashTarget()'>Стереть и прошить целевой МК</button>"
"<div id='swd_st'></div>"
"</div>"

"<div class='card'>"
"<h2>4. Памятка по подключению (LuatOS ESP32-C3)</h2>"
"<table>"
"<tr><th>Сигнал</th><th>Пин ESP32-C3</th><th>Назначение</th></tr>"
"<tr><td><span class='badge'>SWCLK</span> / TCK</td><td><b>IO6</b></td><td>Тактовый сигнал (обязательно)</td></tr>"
"<tr><td><span class='badge'>SWDIO</span> / TMS</td><td><b>IO7</b></td><td>Линия данных (обязательно)</td></tr>"
"<tr><td><span class='badge'>nRESET</span></td><td><b>IO5</b></td><td>Аппаратный сброс МК</td></tr>"
"<tr><td><span class='badge'>GND</span></td><td><b>GND</b></td><td>Общая земля (обязательно)</td></tr>"
"<tr><td><span class='badge'>TVCC</span></td><td><b>3V3</b></td><td>Только если у МК нет своего питания</td></tr>"
"<tr><td>TDI / TDO / nTRST</td><td>IO9 / IO8 / IO4</td><td>Полный JTAG (опционально)</td></tr>"
"</table>"
"<p style='font-size:13px;color:#8b949e;margin:10px 0 0'>"
"• <b>elaphureLink (Keil):</b> порт <code>3240</code> (IP или <code>dap.local</code>)<br>"
"• <b>SEGGER RTT (Telnet):</b> порт <code>9090</code> (PuTTY / Tera Term)"
"</p></div>"

"<script>"
"function scan(){"
"let s=document.getElementById('nets');"
"s.innerHTML='<option>Поиск сетей...</option>';"
"fetch('/scan').then(r=>r.json()).then(d=>{"
"s.innerHTML='<option value=\"\">-- Выберите сеть --</option>';"
"d.forEach(n=>{let o=document.createElement('option');o.value=n.ssid;o.text=n.ssid+' ('+n.rssi+' dBm)';s.appendChild(o);});"
"}).catch(()=>{s.innerHTML='<option>Ошибка сканирования</option>';});"
"}"
"function uploadOTA(){"
"let f=document.getElementById('fw').files[0];"
"let st=document.getElementById('ota_st');"
"if(!f){st.innerText='Сначала выберите .bin файл!';return;}"
"let xhr=new XMLHttpRequest();"
"xhr.open('POST','/ota',true);"
"xhr.upload.onprogress=function(e){if(e.lengthComputable){let p=Math.round((e.loaded/e.total)*100);st.innerText='Загрузка: '+p+'%';}};"
"xhr.onload=function(){st.innerText=xhr.responseText;};"
"xhr.onerror=function(){st.innerText='Ошибка передачи по сети!';};"
"xhr.send(f);"
"}"
"function probeSwd(){"
"let d=document.getElementById('swd_id');d.innerHTML='<span style=\"color:#8b949e\">Опрос SWD...</span>';"
"fetch('/swd_probe').then(r=>r.text()).then(t=>{d.innerHTML=t;}).catch(()=>{d.innerText='Ошибка запроса';});"
"}"
"function resetSwd(){"
"let d=document.getElementById('swd_id');d.innerHTML='<span style=\"color:#8b949e\">Сброс МК (nRESET)...</span>';"
"fetch('/swd_reset').then(r=>r.text()).then(t=>{d.innerHTML='<span style=\"color:#3fb950\">'+t+'</span>';}).catch(()=>{d.innerText='Ошибка сброса';});"
"}"
"function flashTarget(){"
"let f=document.getElementById('tfw').files[0];"
"let p=document.getElementById('prof').value;"
"let st=document.getElementById('swd_st');"
"if(!f){st.innerText='Выберите .bin файл прошивки!';return;}"
"st.innerText='Стирание страниц и запись по SWD...';"
"let xhr=new XMLHttpRequest();"
"xhr.open('POST','/swd_flash?prof='+p,true);"
"xhr.upload.onprogress=function(e){if(e.lengthComputable){let pct=Math.round((e.loaded/e.total)*100);st.innerText='Передача: '+pct+'%';}};"
"xhr.onload=function(){st.innerText=xhr.responseText;};"
"xhr.onerror=function(){st.innerText='Ошибка сети!';};"
"xhr.send(f);"
"}"
"</script></body></html>";



static void url_decode(char *dst, const char *src) {
    char a, b;
    while (*src) {
        if ((*src == '%') && ((a = src[1]) && (b = src[2])) && (isxdigit((int)a) && isxdigit((int)b))) {
            a = (a >= 'a') ? (a - 'a' + 10) : ((a >= 'A') ? (a - 'A' + 10) : (a - '0'));
            b = (b >= 'a') ? (b - 'a' + 10) : ((b >= 'A') ? (b - 'A' + 10) : (b - '0'));
            *dst++ = 16 * a + b;
            src += 3;
        } else if (*src == '+') {
            *dst++ = ' ';
            src++;
        } else {
            *dst++ = *src++;
        }
    }
    *dst = '\0';
}

static void save_wifi_nvs(const char *ssid, const char *pass) {
    nvs_handle_t h;
    if (nvs_open("wifi_cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid);
        nvs_set_str(h, "pass", pass);
        nvs_commit(h);
        nvs_close(h);
    }
}

static bool load_wifi_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("wifi_cfg", NVS_READONLY, &h) != ESP_OK) return false;
    size_t s_len = sizeof(s_saved_ssid);
    size_t p_len = sizeof(s_saved_pass);
    esp_err_t e1 = nvs_get_str(h, "ssid", s_saved_ssid, &s_len);
    esp_err_t e2 = nvs_get_str(h, "pass", s_saved_pass, &p_len);
    nvs_close(h);
    return (e1 == ESP_OK && e2 == ESP_OK && strlen(s_saved_ssid) > 0);
}

static esp_err_t root_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t scan_get_handler(httpd_req_t *req) {
    wifi_scan_config_t scan_cfg = { .show_hidden = false };
    if (esp_wifi_scan_start(&scan_cfg, true) != ESP_OK) {
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "[]", 2);
    }
    uint16_t ap_num = 15;
    wifi_ap_record_t ap_records[15];
    esp_wifi_scan_get_ap_records(&ap_num, ap_records);

    char *json = malloc(1536);
    if (!json) return httpd_resp_send_500(req);
    int pos = 0;
    pos += snprintf(json + pos, 1536 - pos, "[");
    for (int i = 0; i < ap_num; i++) {
        if (strlen((char *)ap_records[i].ssid) == 0) continue;
        pos += snprintf(json + pos, 1536 - pos, "%s{\"ssid\":\"%s\",\"rssi\":%d}",
                        (pos > 1) ? "," : "", (char *)ap_records[i].ssid, ap_records[i].rssi);
        if (pos > 1400) break;
    }
    snprintf(json + pos, 1536 - pos, "]");
    httpd_resp_set_type(req, "application/json");
    esp_err_t res = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return res;
}


static esp_err_t save_post_handler(httpd_req_t *req) {
    char buf[256] = {0};
    int len = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (len <= 0) return httpd_resp_send_500(req);

    char raw_ssid[64] = {0}, raw_pass[128] = {0};
    char ssid[33] = {0}, pass[65] = {0};

    char *p_ssid = strstr(buf, "ssid=");
    char *p_pass = strstr(buf, "pass=");
    if (p_ssid) {
        p_ssid += 5;
        char *amp = strchr(p_ssid, '&');
        size_t n = amp ? (size_t)(amp - p_ssid) : strlen(p_ssid);
        if (n >= sizeof(raw_ssid)) n = sizeof(raw_ssid) - 1;
        strncpy(raw_ssid, p_ssid, n);
        url_decode(ssid, raw_ssid);
    }
    if (p_pass) {
        p_pass += 5;
        char *amp = strchr(p_pass, '&');
        size_t n = amp ? (size_t)(amp - p_pass) : strlen(p_pass);
        if (n >= sizeof(raw_pass)) n = sizeof(raw_pass) - 1;
        strncpy(raw_pass, p_pass, n);
        url_decode(pass, raw_pass);
    }

    save_wifi_nvs(ssid, pass);
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, "<html><body style='background:#121417;color:#fff;font-family:sans-serif;text-align:center;padding-top:40px'>"
                         "<h2>Сохранено! Перезагрузка платы...</h2></body></html>", HTTPD_RESP_USE_STRLEN);
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
    return ESP_OK;
}

static esp_err_t ota_post_handler(httpd_req_t *req) {
    const esp_partition_t *update_partition = esp_ota_get_next_update_partition(NULL);
    if (!update_partition) {
        return httpd_resp_send(req, "Ошибка: раздел OTA не найден в таблице разделов!", HTTPD_RESP_USE_STRLEN);
    }

    esp_ota_handle_t ota_handle = 0;
    esp_err_t err = esp_ota_begin(update_partition, OTA_WITH_SEQUENTIAL_WRITES, &ota_handle);
    if (err != ESP_OK) {
        return httpd_resp_send(req, "Ошибка инициализации OTA!", HTTPD_RESP_USE_STRLEN);
    }

    char *ota_buf = malloc(1024);
    if (!ota_buf) {
        esp_ota_abort(ota_handle);
        return httpd_resp_send_500(req);
    }

    int remaining = req->content_len;
    bool ok = true;
    while (remaining > 0) {
        int to_read = (remaining > 1024) ? 1024 : remaining;
        int r = httpd_req_recv(req, ota_buf, to_read);
        if (r <= 0) {
            ok = false;
            break;
        }
        if (esp_ota_write(ota_handle, ota_buf, r) != ESP_OK) {
            ok = false;
            break;
        }
        remaining -= r;
    }
    free(ota_buf);

    if (!ok || esp_ota_end(ota_handle) != ESP_OK) {
        return httpd_resp_send(req, "Ошибка записи прошивки (проверьте, что выбран app.bin)!", HTTPD_RESP_USE_STRLEN);
    }

    if (esp_ota_set_boot_partition(update_partition) != ESP_OK) {
        return httpd_resp_send(req, "Ошибка переключения загрузочного раздела!", HTTPD_RESP_USE_STRLEN);
    }

    httpd_resp_send(req, "Прошивка успешно обновлена! Перезагрузка через 2 сек...", HTTPD_RESP_USE_STRLEN);
    vTaskDelay(pdMS_TO_TICKS(2000));
    esp_restart();
    return ESP_OK;
}


static esp_err_t swd_probe_get_handler(httpd_req_t *req) {
    swd_target_info_t info;
    char resp[640];
    httpd_resp_set_type(req, "text/html");

    if (!swd_flasher_probe(&info)) {
        return httpd_resp_send(req,
            "<div style='color:#f85149;margin-top:8px'><b>Нет ответа по SWD!</b> Проверьте IO6 (SWCLK), IO7 (SWDIO), GND и питание 3.3 В целевой платы.</div>",
            HTTPD_RESP_USE_STRLEN);
    }

    char flash_str[48];
    if (info.rdp_locked) {
        strcpy(flash_str, "<span style='color:#f85149'>Заблокировано (RDP) или нестандартный адрес</span>");
    } else {
        snprintf(flash_str, sizeof(flash_str), "<b>%u КБ</b> (рекомендуется профиль: %s)",
                 info.flash_kb, (info.flash_kb >= 256) ? "2KB" : "1KB");
    }

    snprintf(resp, sizeof(resp),
        "<table style='margin-top:8px'>"
        "<tr><th colspan='2' style='color:#3fb950'>Связь по SWD установлена</th></tr>"
        "<tr><td>Ядро ARM</td><td><b>%s</b></td></tr>"
        "<tr><td>DPIDR (SWD ID)</td><td><code>0x%08lX</code></td></tr>"
        "<tr><td>CPUID</td><td><code>0x%08lX</code></td></tr>"
        "<tr><td>DBGMCU IDCODE</td><td><code>0x%08lX</code></td></tr>"
        "<tr><td>Объём Flash</td><td>%s</td></tr>"
        "<tr><td>Семейство</td><td>%s</td></tr>"
        "</table>",
        info.core_name,
        (unsigned long)info.dpidr,
        (unsigned long)info.cpuid,
        (unsigned long)info.dbgmcu_id,
        flash_str,
        info.family_hint);

    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}


static esp_err_t swd_flash_post_handler(httpd_req_t *req) {
    char q[32] = {0};
    swd_flash_profile_t prof = SWD_PROFILE_1KB_16BIT;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char val[8] = {0};
        if (httpd_query_key_value(q, "prof", val, sizeof(val)) == ESP_OK) {
            int p = atoi(val);
            if (p >= 0 && p <= 2) prof = (swd_flash_profile_t)p;
        }
    }

    if (req->content_len <= 0 || req->content_len > 512 * 1024) {
        return httpd_resp_send(req, "Некорректный размер .bin файла (до 512 КБ)!", HTTPD_RESP_USE_STRLEN);
    }

    static swd_flash_ctx_t ctx;
    if (!swd_flasher_begin(&ctx, prof, (uint32_t)req->content_len)) {
        return httpd_resp_send(req, ctx.error, HTTPD_RESP_USE_STRLEN);
    }

    uint8_t *buf = malloc(1024);
    if (!buf) {
        swd_flasher_abort(&ctx);
        return httpd_resp_send_500(req);
    }

    int remaining = req->content_len;
    bool ok = true;
    while (remaining > 0) {
        int to_read = (remaining > 1024) ? 1024 : remaining;
        int r = httpd_req_recv(req, (char *)buf, to_read);
        if (r <= 0 || !swd_flasher_write(&ctx, buf, (size_t)r)) {
            ok = false;
            break;
        }
        remaining -= r;
    }
    free(buf);

    if (!ok) {
        swd_flasher_abort(&ctx);
        return httpd_resp_send(req, ctx.error[0] ? ctx.error : "Сбой при записи Flash!", HTTPD_RESP_USE_STRLEN);
    }

    swd_flasher_finish(&ctx);
    char done_msg[128];
    snprintf(done_msg, sizeof(done_msg),
             "Готово! Стерто страниц: %lu, записано: %lu байт (DPIDR=0x%08lX). МК перезапущен!",
             (unsigned long)ctx.erased_pages, (unsigned long)ctx.bytes_written, (unsigned long)ctx.dpidr);
    return httpd_resp_send(req, done_msg, HTTPD_RESP_USE_STRLEN);
}


static void start_webserver(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 6144;
    httpd_handle_t server = NULL;
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t u_root  = { .uri = "/",          .method = HTTP_GET,  .handler = root_get_handler };
        httpd_uri_t u_scan  = { .uri = "/scan",      .method = HTTP_GET,  .handler = scan_get_handler };
        httpd_uri_t u_save  = { .uri = "/save",      .method = HTTP_POST, .handler = save_post_handler };
        httpd_uri_t u_ota   = { .uri = "/ota",       .method = HTTP_POST, .handler = ota_post_handler };
        httpd_uri_t u_probe = { .uri = "/swd_probe", .method = HTTP_GET,  .handler = swd_probe_get_handler };
        httpd_uri_t u_rst   = { .uri = "/swd_reset", .method = HTTP_GET,  .handler = swd_reset_get_handler };
        httpd_uri_t u_flash = { .uri = "/swd_flash", .method = HTTP_POST, .handler = swd_flash_post_handler };

        httpd_register_uri_handler(server, &u_root);
        httpd_register_uri_handler(server, &u_scan);
        httpd_register_uri_handler(server, &u_save);
        httpd_register_uri_handler(server, &u_ota);
        httpd_register_uri_handler(server, &u_probe);
        httpd_register_uri_handler(server, &u_rst);
        httpd_register_uri_handler(server, &u_flash);

        ESP_LOGI(TAG, "Web interface started on http://%s/", s_current_ip);
    }
}


static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < 5) {
            esp_wifi_connect();
            s_retry_num++;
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
    s_is_ap_mode = true;
    strcpy(s_current_ip, "192.168.4.1");
    esp_wifi_stop();
    esp_wifi_set_mode(WIFI_MODE_APSTA);
    wifi_config_t ap_cfg = {
        .ap = {
            .ssid = "Wireless-DAP-Setup",
            .ssid_len = strlen("Wireless-DAP-Setup"),
            .password = "12345678",
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK
        }
    };
    esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
    esp_wifi_start();
    ESP_LOGW(TAG, "AP Mode started: SSID='Wireless-DAP-Setup', PASS='12345678', URL=http://192.168.4.1");
}

static void wifi_cli_task(void *arg) {
    usb_serial_jtag_driver_config_t usb_cfg = {
        .rx_buffer_size = 256,
        .tx_buffer_size = 256,
    };
    usb_serial_jtag_driver_install(&usb_cfg);

    char line[128];
    int idx = 0;
    const char *banner = "\r\n[CLI] Ready. Type 'help' for commands.\r\n> ";
    usb_serial_jtag_write_bytes((const uint8_t *)banner, strlen(banner), pdMS_TO_TICKS(100));

    while (1) {
        uint8_t ch;
        int len = usb_serial_jtag_read_bytes(&ch, 1, pdMS_TO_TICKS(50));
        if (len <= 0) continue;

        if (ch == '\r' || ch == '\n') {
            if (idx == 0) continue;
            line[idx] = '\0';
            idx = 0;
            usb_serial_jtag_write_bytes((const uint8_t *)"\r\n", 2, pdMS_TO_TICKS(50));

            if (strcmp(line, "help") == 0 || strcmp(line, "?") == 0) {
                const char *help_msg =
                    "--- Wireless DAP CLI Help ---\r\n"
                    "  wifi <ssid> <pass>  - Save Wi-Fi credentials & reboot\r\n"
                    "  scan                - Scan available 2.4 GHz Wi-Fi networks\r\n"
                    "  status              - Show current mode, SSID and IP\r\n"
                    "  portal              - Reset Wi-Fi & start Setup AP (192.168.4.1)\r\n"
                    "  reboot              - Restart ESP32-C3\r\n"
                    "  help | ?            - Show this help message\r\n"
                    "  Ports: elaphureLink=3240, RTT Telnet=9090, Web=80\r\n"
                    "  SWD (ESP32-C3): SWCLK=IO6, SWDIO=IO7, nRESET=IO5\r\n> ";
                usb_serial_jtag_write_bytes((const uint8_t *)help_msg, strlen(help_msg), pdMS_TO_TICKS(100));
            } else if (strcmp(line, "scan") == 0) {
                const char *sc_msg = "[CLI] Scanning Wi-Fi networks...\r\n";
                usb_serial_jtag_write_bytes((const uint8_t *)sc_msg, strlen(sc_msg), pdMS_TO_TICKS(100));

                wifi_scan_config_t scan_cfg = { .show_hidden = false };
                if (esp_wifi_scan_start(&scan_cfg, true) == ESP_OK) {
                    uint16_t ap_num = 15;
                    wifi_ap_record_t ap_records[15];
                    esp_wifi_scan_get_ap_records(&ap_num, ap_records);

                    for (int i = 0; i < ap_num; i++) {
                        if (strlen((char *)ap_records[i].ssid) == 0) continue;
                        char item[80];
                        int n = snprintf(item, sizeof(item), "  %2d) %-32s (%d dBm)\r\n",
                                         i + 1, (char *)ap_records[i].ssid, ap_records[i].rssi);
                        usb_serial_jtag_write_bytes((const uint8_t *)item, n, pdMS_TO_TICKS(100));
                    }
                    usb_serial_jtag_write_bytes((const uint8_t *)"> ", 2, pdMS_TO_TICKS(50));
                } else {
                    const char *err_msg = "[CLI] Scan failed.\r\n> ";
                    usb_serial_jtag_write_bytes((const uint8_t *)err_msg, strlen(err_msg), pdMS_TO_TICKS(100));
                }
            } else if (strncmp(line, "wifi ", 5) == 0) {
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
                char msg[128];
                int n = snprintf(msg, sizeof(msg), "[CLI] Mode: %s | SSID: '%s' | IP: %s\r\n> ",
                                 s_is_ap_mode ? "AP" : "STA", s_saved_ssid, s_current_ip);
                usb_serial_jtag_write_bytes((const uint8_t *)msg, n, pdMS_TO_TICKS(100));
            } else if (strcmp(line, "portal") == 0) {
                const char *msg = "[CLI] Resetting Wi-Fi & starting AP Portal...\r\n";
                usb_serial_jtag_write_bytes((const uint8_t *)msg, strlen(msg), pdMS_TO_TICKS(100));
                save_wifi_nvs("", "");
                vTaskDelay(pdMS_TO_TICKS(300));
                esp_restart();
            } else if (strcmp(line, "reboot") == 0) {
                esp_restart();
            } else {
                const char *msg = "[CLI] Unknown command. Type 'help'.\r\n> ";
                usb_serial_jtag_write_bytes((const uint8_t *)msg, strlen(msg), pdMS_TO_TICKS(100));
            }
        } else if (ch == 8 || ch == 127) {
            if (idx > 0) {
                idx--;
                usb_serial_jtag_write_bytes((const uint8_t *)"\b \b", 3, pdMS_TO_TICKS(50));
            }
        } else if (idx + 1 < sizeof(line) && isprint(ch)) {
            line[idx++] = (char)ch;
            usb_serial_jtag_write_bytes(&ch, 1, pdMS_TO_TICKS(50));
        }
    }
}

void wifi_portal_init(void) {
    s_wifi_ev = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);

    xTaskCreate(wifi_cli_task, "wifi_cli", 4096, NULL, 3, NULL);

    gpio_reset_pin(BOOT_BTN_GPIO);
    gpio_set_direction(BOOT_BTN_GPIO, GPIO_MODE_INPUT);
    gpio_pullup_en(BOOT_BTN_GPIO);
    vTaskDelay(pdMS_TO_TICKS(50));
    bool force_portal = (gpio_get_level(BOOT_BTN_GPIO) == 0);

    if (force_portal || !load_wifi_nvs()) {
        start_ap_mode();
    } else {
        esp_wifi_set_mode(WIFI_MODE_STA);
        wifi_config_t sta_cfg = {0};
        memcpy(sta_cfg.sta.ssid, s_saved_ssid, sizeof(sta_cfg.sta.ssid) - 1);
        memcpy(sta_cfg.sta.password, s_saved_pass, sizeof(sta_cfg.sta.password) - 1);

        esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
        esp_wifi_start();

        EventBits_t bits = xEventGroupWaitBits(s_wifi_ev, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(10000));
        if (!(bits & WIFI_CONNECTED_BIT)) {
            start_ap_mode();
        } else {
            esp_wifi_set_ps(WIFI_PS_NONE);
        }
    }

    start_webserver();
}


static esp_err_t swd_reset_get_handler(httpd_req_t *req) {
    if (g_swd_mutex) xSemaphoreTake(g_swd_mutex, portMAX_DELAY);
    gpio_reset_pin(GPIO_NUM_5);
    gpio_set_direction(GPIO_NUM_5, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_5, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(GPIO_NUM_5, 1);
    gpio_set_direction(GPIO_NUM_5, GPIO_MODE_INPUT); // Возвращаем в Z-состояние
    if (g_swd_mutex) xSemaphoreGive(g_swd_mutex);
    return httpd_resp_send(req, "Аппаратный сброс (nRESET / IO5) выполнен!", HTTPD_RESP_USE_STRLEN);
}

