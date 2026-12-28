#include "main/rtt_telnet.h"
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <fcntl.h>
#include "esp_log.h"
#include "lwip/sockets.h"
#include "components/DAP/include/DAP.h"

static const char *TAG = "RTT_TELNET";
SemaphoreHandle_t g_swd_mutex = NULL;

// Команды DAP_Transfer (если не определены в DAP.h)
#ifndef DAP_PORT_SWD
#define DAP_PORT_SWD        1U
#endif
#ifndef DP_ABORT
#define DP_ABORT            0x00U
#endif
#ifndef DP_CTRL_STAT
#define DP_CTRL_STAT        0x04U
#endif
#ifndef DP_SELECT
#define DP_SELECT           0x08U
#endif
#ifndef AP_CSW
#define AP_CSW              0x00U
#endif
#ifndef AP_TAR
#define AP_TAR              0x04U
#endif
#ifndef AP_DRW
#define AP_DRW              0x0CU
#endif

// Структура заголовка SEGGER_RTT_CB
typedef struct __attribute__((packed)) {
    char acID[16];          // "SEGGER RTT"
    int32_t MaxNumUpBuffers;
    int32_t MaxNumDownBuffers;
} rtt_cb_header_t;

// Структура дескриптора канала SEGGER_RTT_BUFFER_UP / DOWN
typedef struct __attribute__((packed)) {
    uint32_t sName;         // Указатель на имя в памяти МК
    uint32_t pBuffer;       // Адрес кольцевого буфера в ОЗУ МК
    uint32_t SizeOfBuffer;  // Размер буфера
    uint32_t WrOff;         // Индекс записи
    uint32_t RdOff;         // Индекс чтения
    uint32_t Flags;
} rtt_ring_desc_t;

// Вспомогательная функция SWD: чтение/запись одного 32-битного регистра DP/AP
static bool swd_transfer_word(uint8_t req, uint32_t *data) {
    uint8_t tx[8] = { ID_DAP_Transfer, 0x00, 0x01, req };
    uint8_t rx[8] = { 0 };
    if (!(req & DAP_TRANSFER_RnW)) {
        memcpy(&tx[4], data, 4);
    }
    DAP_ProcessCommand(tx, rx);
    if (rx[0] != ID_DAP_Transfer || rx[1] != 1 || rx[2] != DAP_TRANSFER_OK) {
        return false;
    }
    if (req & DAP_TRANSFER_RnW) {
        memcpy(data, &rx[3], 4);
    }
    return true;
}

// Инициализация SWD и включение Debug Power
static bool swd_target_init(void) {
    uint8_t tx[24], rx[24];
    uint32_t val = 0;

    // 1. Подключение порта SWD
    tx[0] = ID_DAP_Connect;
    tx[1] = DAP_PORT_SWD;
    DAP_ProcessCommand(tx, rx);

    // 2. Установка частоты (2 МГц)
    uint32_t clock = 2000000;
    tx[0] = ID_DAP_SWJ_Clock;
    memcpy(&tx[1], &clock, 4);
    DAP_ProcessCommand(tx, rx);

    // 3. SWJ Sequence: 56 тактов '1' + код переключения JTAG->SWD (0xE79E) + 56 тактов '1'
    const uint8_t swj_seq[] = {
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0x9E, 0xE7,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0x00
    };
    tx[0] = ID_DAP_SWJ_Sequence;
    tx[1] = sizeof(swj_seq) * 8;
    memcpy(&tx[2], swj_seq, sizeof(swj_seq));
    DAP_ProcessCommand(tx, rx);

    // 4. Чтение DPIDR (обязательно после сброса линии)
    if (!swd_transfer_word(DAP_TRANSFER_RnW | DP_ABORT, &val)) return false;

    // 5. Сброс ошибок в ABORT и подача питания на Debug Domain
    val = 0x1E;
    swd_transfer_word(DP_ABORT, &val);
    val = 0x50000000; // CSYSPWRUPREQ | CDBGPWRUPREQ
    if (!swd_transfer_word(DP_CTRL_STAT, &val)) return false;
    vTaskDelay(pdMS_TO_TICKS(5));

    // 6. Выбор банка AP 0 и настройка CSW (32-bit, автоинкремент)
    val = 0x00000000;
    swd_transfer_word(DP_SELECT, &val);
    val = 0x23000012; // 32-bit size, AddrInc = single
    return swd_transfer_word(DAP_TRANSFER_APnDP | AP_CSW, &val);
}

// Чтение блока памяти целевого МК (адрес и длина кратны 4 байтам)
static bool swd_read_mem(uint32_t addr, void *buf, uint32_t len) {
    uint8_t *dst = (uint8_t *)buf;
    while (len > 0) {
        uint32_t chunk = (len > 512) ? 512 : len;
        uint32_t words = chunk / 4;
        if (!swd_transfer_word(DAP_TRANSFER_APnDP | AP_TAR, &addr)) return false;

        uint8_t tx[8] = {
            ID_DAP_TransferBlock, 0x00,
            (uint8_t)(words & 0xFF), (uint8_t)(words >> 8),
            DAP_TRANSFER_APnDP | DAP_TRANSFER_RnW | AP_DRW
        };
        static uint8_t rx[520];
        DAP_ProcessCommand(tx, rx);
        if (rx[3] != DAP_TRANSFER_OK) return false;

        memcpy(dst, &rx[4], chunk);
        addr += chunk;
        dst += chunk;
        len -= chunk;
    }
    return true;
}

// Запись одного 32-битного слова в память МК (для обновления RdOff / WrOff)
static bool swd_write_u32(uint32_t addr, uint32_t val) {
    if (!swd_transfer_word(DAP_TRANSFER_APnDP | AP_TAR, &addr)) return false;
    return swd_transfer_word(DAP_TRANSFER_APnDP | AP_DRW, &val);
}

// Поиск структуры "_SEGGER_RTT" в ОЗУ целевого МК
static uint32_t rtt_find_cb(uint32_t ram_start, uint32_t ram_size) {
    static uint8_t scan_buf[512];
    const char magic[16] = "SEGGER RTT";
    for (uint32_t offset = 0; offset < ram_size; offset += sizeof(scan_buf)) {
        if (!swd_read_mem(ram_start + offset, scan_buf, sizeof(scan_buf))) break;
        for (uint32_t i = 0; i <= sizeof(scan_buf) - 16; i += 4) {
            if (memcmp(&scan_buf[i], magic, 16) == 0) {
                return ram_start + offset + i;
            }
        }
    }
    return 0;
}

typedef struct {
    uint16_t port;
    uint32_t ram_start;
    uint32_t ram_size;
} rtt_cfg_t;

static void rtt_telnet_task(void *arg) {
    rtt_cfg_t cfg = *(rtt_cfg_t *)arg;
    int listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int opt = 1;
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_addr.s_addr = htonl(INADDR_ANY),
        .sin_port = htons(cfg.port)
    };
    bind(listen_sock, (struct sockaddr *)&addr, sizeof(addr));
    listen(listen_sock, 1);
    ESP_LOGI(TAG, "RTT Telnet server listening on port %d", cfg.port);

    static uint8_t rtt_tmp[1024];

    while (1) {
        int client = accept(listen_sock, NULL, NULL);
        if (client < 0) continue;
        ESP_LOGI(TAG, "RTT Telnet client connected");

        int flags = fcntl(client, F_GETFL, 0);
        fcntl(client, F_SETFL, flags | O_NONBLOCK);

        uint32_t cb_addr = 0;
        xSemaphoreTake(g_swd_mutex, portMAX_DELAY);
        if (swd_target_init()) {
            cb_addr = rtt_find_cb(cfg.ram_start, cfg.ram_size);
        }
        xSemaphoreGive(g_swd_mutex);

        if (cb_addr == 0) {
            const char *msg = "ERROR: _SEGGER_RTT control block not found in RAM!\r\n";
            send(client, msg, strlen(msg), 0);
            close(client);
            continue;
        }

        char ok_msg[64];
        snprintf(ok_msg, sizeof(ok_msg), "Connected to SEGGER RTT @ 0x%08lX\r\n", (unsigned long)cb_addr);
        send(client, ok_msg, strlen(ok_msg), 0);

        uint32_t up0_addr = cb_addr + sizeof(rtt_cb_header_t);

        while (1) {
            char rx_char;
            int r = recv(client, &rx_char, 1, 0);
            if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                break;
            }

            xSemaphoreTake(g_swd_mutex, portMAX_DELAY);
            rtt_ring_desc_t up0;
            if (swd_read_mem(up0_addr, &up0, sizeof(up0)) && up0.SizeOfBuffer > 0) {
                uint32_t rd = up0.RdOff;
                uint32_t wr = up0.WrOff;
                if (rd != wr && rd < up0.SizeOfBuffer && wr < up0.SizeOfBuffer) {
                    uint32_t avail = (wr > rd) ? (wr - rd) : (up0.SizeOfBuffer - rd);
                    uint32_t aligned_rd = rd & ~3U;
                    uint32_t aligned_len = ((rd + avail + 3) & ~3U) - aligned_rd;
                    if (aligned_len > sizeof(rtt_tmp)) aligned_len = sizeof(rtt_tmp);

                    if (swd_read_mem(up0.pBuffer + aligned_rd, rtt_tmp, aligned_len)) {
                        uint32_t valid_bytes = aligned_len - (rd - aligned_rd);
                        if (valid_bytes > avail) valid_bytes = avail;
                        send(client, &rtt_tmp[rd - aligned_rd], valid_bytes, 0);

                        uint32_t new_rd = (rd + valid_bytes) % up0.SizeOfBuffer;
                        swd_write_u32(up0_addr + offsetof(rtt_ring_desc_t, RdOff), new_rd);
                    }
                }
            }
            xSemaphoreGive(g_swd_mutex);

            vTaskDelay(pdMS_TO_TICKS(15));
        }

        close(client);
        ESP_LOGI(TAG, "RTT Telnet client disconnected");
    }
}

void rtt_telnet_start(uint16_t port, uint32_t ram_start, uint32_t ram_size) {
    if (!g_swd_mutex) {
        g_swd_mutex = xSemaphoreCreateMutex();
    }
    static rtt_cfg_t cfg;
    cfg.port = port;
    cfg.ram_start = ram_start;
    cfg.ram_size = ram_size;
    xTaskCreate(rtt_telnet_task, "rtt_telnet", 4096, &cfg, 5, NULL);
}
