#include "main/swd_flasher.h"
#include "main/rtt_telnet.h"
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "components/DAP/include/DAP.h"
#include "main/rtt_telnet.h"


static const char *TAG = "SWD_FLASHER";

// Регистры ARM CoreSight DP / AP / Cortex-M Debug
#ifndef DAP_PORT_SWD
#define DAP_PORT_SWD        1U
#endif
#define REG_DP_IDCODE       0x00
#define REG_DP_ABORT        0x00
#define REG_DP_CTRL_STAT    0x04
#define REG_DP_SELECT       0x08
#define REG_AP_CSW          0x00
#define REG_AP_TAR          0x04
#define REG_AP_DRW          0x0C

#define DHCSR_ADDR          0xE000EDF0UL
#define AIRCR_ADDR          0xE000ED0CUL
#define FLASH_BASE_ADDR     0x08000000UL

// Контроллер Flash (0x40022000 — общий для STM32F1/F0/F3, GD32, APM32, HK32, AT32, N32)
#define FPEC_BASE           0x40022000UL
#define FPEC_KEYR           (FPEC_BASE + 0x04UL)
#define FPEC_SR             (FPEC_BASE + 0x0CUL)
#define FPEC_CR             (FPEC_BASE + 0x10UL)
#define FPEC_AR             (FPEC_BASE + 0x14UL)

#define FPEC_KEY1           0x45670123UL
#define FPEC_KEY2           0xCDEF89ABUL

#define FPEC_SR_BSY         (1UL << 0)
#define FPEC_SR_PGERR       (1UL << 2)
#define FPEC_SR_WRPRTERR    (1UL << 4)
#define FPEC_SR_EOP         (1UL << 5)

#define FPEC_CR_PG          (1UL << 0)
#define FPEC_CR_PER         (1UL << 1)
#define FPEC_CR_STRT        (1UL << 6)
#define FPEC_CR_LOCK        (1UL << 7)

// Выравнивание CSW по размеру транзакции (16-бит = 0x1, 32-бит = 0x2)
#define CSW_16BIT           0x23000001UL
#define CSW_32BIT           0x23000002UL

static uint32_t s_cur_csw = 0;

static bool dap_rw_word(uint8_t req, uint32_t *data) {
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

static bool set_csw(uint32_t csw) {
    if (s_cur_csw == csw) return true;
    if (!dap_rw_word(DAP_TRANSFER_APnDP | REG_AP_CSW, &csw)) return false;
    s_cur_csw = csw;
    return true;
}

static bool mem_write_u32(uint32_t addr, uint32_t val) {
    if (!set_csw(CSW_32BIT)) return false;
    if (!dap_rw_word(DAP_TRANSFER_APnDP | REG_AP_TAR, &addr)) return false;
    return dap_rw_word(DAP_TRANSFER_APnDP | REG_AP_DRW, &val);
}

static bool mem_read_u32(uint32_t addr, uint32_t *val) {
    if (!set_csw(CSW_32BIT)) return false;
    if (!dap_rw_word(DAP_TRANSFER_APnDP | REG_AP_TAR, &addr)) return false;
    return dap_rw_word(DAP_TRANSFER_APnDP | DAP_TRANSFER_RnW | REG_AP_DRW, val);
}

// Запись 16-битного полуслова в правильную полосу байт шины AHB (AP DRW)
static bool mem_write_u16(uint32_t addr, uint16_t val) {
    if (!set_csw(CSW_16BIT)) return false;
    if (!dap_rw_word(DAP_TRANSFER_APnDP | REG_AP_TAR, &addr)) return false;
    uint32_t lane_val = (addr & 2U) ? ((uint32_t)val << 16) : (uint32_t)val;
    return dap_rw_word(DAP_TRANSFER_APnDP | REG_AP_DRW, &lane_val);
}

static bool swd_connect_and_halt(uint32_t *out_dpidr, bool halt_cpu) {
    uint8_t tx[24], rx[24];
    uint32_t val = 0;
    s_cur_csw = 0;

    tx[0] = ID_DAP_Connect;
    tx[1] = DAP_PORT_SWD;
    DAP_ProcessCommand(tx, rx);

    uint32_t clock = 1000000;
    tx[0] = ID_DAP_SWJ_Clock;
    memcpy(&tx[1], &clock, 4);
    DAP_ProcessCommand(tx, rx);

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

    if (!dap_rw_word(DAP_TRANSFER_RnW | REG_DP_IDCODE, &val) || val == 0 || val == 0xFFFFFFFF) {
        return false;
    }
    if (out_dpidr) *out_dpidr = val;

    val = 0x1E;
    dap_rw_word(REG_DP_ABORT, &val);
    val = 0x50000000UL;
    if (!dap_rw_word(REG_DP_CTRL_STAT, &val)) return false;
    vTaskDelay(pdMS_TO_TICKS(10));

    val = 0x00000000UL;
    dap_rw_word(REG_DP_SELECT, &val);

    if (halt_cpu) {
        // Останавливаем ядро Cortex-M (DBGKEY = 0xA05F << 16 | C_HALT | C_DEBUGEN)
        if (!mem_write_u32(DHCSR_ADDR, 0xA05F0003UL)) return false;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return true;
}

static bool flash_wait_ready(uint32_t timeout_ms) {
    uint32_t sr = 0;
    TickType_t start = xTaskGetTickCount();
    while (1) {
        if (!mem_read_u32(FPEC_SR, &sr)) return false;
        if (!(sr & FPEC_SR_BSY)) {
            if (sr & (FPEC_SR_PGERR | FPEC_SR_WRPRTERR)) {
                return false;
            }
            return true;
        }
        if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(timeout_ms)) {
            return false;
        }
        vTaskDelay(1);
    }
}

static void decode_core_and_family(swd_target_info_t *info) {
    // 1. Декодируем ядро ARM по полю PartNo (биты [15:4]) регистра CPUID (0xE000ED00)
    uint32_t partno = (info->cpuid >> 4) & 0xFFFU;
    switch (partno) {
        case 0xC20: strcpy(info->core_name, "ARM Cortex-M0"); break;
        case 0xC60: strcpy(info->core_name, "ARM Cortex-M0+"); break;
        case 0xC23: strcpy(info->core_name, "ARM Cortex-M3"); break;
        case 0xC24: strcpy(info->core_name, "ARM Cortex-M4"); break;
        case 0xC27: strcpy(info->core_name, "ARM Cortex-M7"); break;
        case 0xD21: strcpy(info->core_name, "ARM Cortex-M33"); break;
        default:    snprintf(info->core_name, sizeof(info->core_name), "ARM (0x%03lX)", (unsigned long)partno); break;
    }

    // 2. Определяем семейство по DEV_ID (биты [11:0] DBGMCU_IDCODE)
    uint32_t dev_id = info->dbgmcu_id & 0xFFFU;
    if (dev_id == 0x410 || dev_id == 0x412 || dev_id == 0x418) {
        strcpy(info->family_hint, "STM32F1 / GD32F1 / APM32F1 / HK32F1 (Page 1KB)");
    } else if (dev_id == 0x414 || dev_id == 0x430) {
        strcpy(info->family_hint, "STM32F1 / GD32F1-F3 High-Density (Page 2KB)");
    } else if (dev_id == 0x440 || dev_id == 0x444 || dev_id == 0x445) {
        strcpy(info->family_hint, "STM32F0 / GD32F1x0 / APM32F0 / HK32F0 (Page 1KB)");
    } else if (dev_id == 0x422 || dev_id == 0x438 || dev_id == 0x446) {
        strcpy(info->family_hint, "STM32F3 / GD32F30x (Page 2KB)");
    } else if ((info->dbgmcu_id & 0xFFFF0000UL) == 0x70030000UL || (info->dbgmcu_id & 0xFFFF0000UL) == 0x70040000UL) {
        strcpy(info->family_hint, "Artery AT32F4xx (0x40022000)");
    } else if (dev_id == 0x413 || dev_id == 0x419 || dev_id == 0x423 || dev_id == 0x431) {
        strcpy(info->family_hint, "STM32F4 / GD32F4 / APM32F4 (Sector Erase)");
    } else {
        strcpy(info->family_hint, "Совместимый Cortex-M (проверьте Flash KB)");
    }
}

bool swd_flasher_probe(swd_target_info_t *info) {
    memset(info, 0, sizeof(*info));
    if (g_swd_mutex) xSemaphoreTake(g_swd_mutex, portMAX_DELAY);

    if (!swd_connect_and_halt(&info->dpidr, false)) {
        if (g_swd_mutex) xSemaphoreGive(g_swd_mutex);
        return false;
    }

    info->connected = true;

    // Читаем CPUID (0xE000ED00) — доступен всегда при подключении по SWD
    mem_read_u32(0xE000ED00UL, &info->cpuid);

    // Читаем DBGMCU_IDCODE (0xE0042000 для M3/M4, 0x40015800 для M0/M0+)
    uint32_t partno = (info->cpuid >> 4) & 0xFFFU;
    uint32_t id_addr = (partno == 0xC20 || partno == 0xC60) ? 0x40015800UL : 0xE0042000UL;
    mem_read_u32(id_addr, &info->dbgmcu_id);

    // Читаем заводской размер Flash (0x1FFFF7E0 для F1/F3/GD32/AT32, 0x1FFFF7CC для F0)
    uint32_t fsize_raw = 0;
    uint32_t fsize_addr = (partno == 0xC20 || partno == 0xC60) ? 0x1FFFF7CCUL : 0x1FFFF7E0UL;
    if (!mem_read_u32(fsize_addr, &fsize_raw) || (fsize_raw & 0xFFFFU) == 0 || (fsize_raw & 0xFFFFU) == 0xFFFFU) {
        info->rdp_locked = true;
    } else {
        info->flash_kb = (uint16_t)(fsize_raw & 0xFFFFU);
    }

    decode_core_and_family(info);

    if (g_swd_mutex) xSemaphoreGive(g_swd_mutex);
    return true;
}


bool swd_flasher_begin(swd_flash_ctx_t *ctx, swd_flash_profile_t profile, uint32_t total_size) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->profile = profile;
    ctx->total_size = total_size;

    if (g_swd_mutex) xSemaphoreTake(g_swd_mutex, portMAX_DELAY);

    if (!swd_connect_and_halt(&ctx->dpidr, true)) {
        strcpy(ctx->error, "Чип не отвечает по SWD! Проверьте IO6/IO7/GND/питание.");
        if (g_swd_mutex) xSemaphoreGive(g_swd_mutex);
        return false;
    }

    // Разблокировка контроллера Flash (0x40022000)
    mem_write_u32(FPEC_KEYR, FPEC_KEY1);
    mem_write_u32(FPEC_KEYR, FPEC_KEY2);

    uint32_t cr = 0;
    if (!mem_read_u32(FPEC_CR, &cr) || (cr & FPEC_CR_LOCK)) {
        strcpy(ctx->error, "Не удалось разблокировать Flash (проверьте RDP защиту)!");
        if (g_swd_mutex) xSemaphoreGive(g_swd_mutex);
        return false;
    }

    // Очистка старых флагов ошибок в SR
    mem_write_u32(FPEC_SR, FPEC_SR_PGERR | FPEC_SR_WRPRTERR | FPEC_SR_EOP);

    // Постраничное стирание строго под размер загружаемого .bin
    uint32_t page_size = (profile == SWD_PROFILE_1KB_16BIT) ? 0x400UL : 0x800UL;
    uint32_t pages = (total_size + page_size - 1) / page_size;
    if (pages == 0) pages = 1;

    ESP_LOGI(TAG, "Erasing %lu pages (page_size=%lu)...", (unsigned long)pages, (unsigned long)page_size);
    for (uint32_t i = 0; i < pages; i++) {
        uint32_t page_addr = FLASH_BASE_ADDR + i * page_size;
        mem_write_u32(FPEC_CR, FPEC_CR_PER);
        mem_write_u32(FPEC_AR, page_addr);
        mem_write_u32(FPEC_CR, FPEC_CR_PER | FPEC_CR_STRT);
        if (!flash_wait_ready(500)) {
            snprintf(ctx->error, sizeof(ctx->error), "Ошибка стирания страницы @ 0x%08lX", (unsigned long)page_addr);
            mem_write_u32(FPEC_CR, FPEC_CR_LOCK);
            if (g_swd_mutex) xSemaphoreGive(g_swd_mutex);
            return false;
        }
        ctx->erased_pages++;
    }

    mem_write_u32(FPEC_CR, 0);
    ctx->active = true;
    return true; // Мьютекс удерживается до завершения записи или abort
}

bool swd_flasher_write(swd_flash_ctx_t *ctx, const uint8_t *data, size_t len) {
    if (!ctx->active) return false;

    if (ctx->profile == SWD_PROFILE_2KB_32BIT) {
        // Режим Nationstech N32: запись 32-битными словами
        for (size_t i = 0; i < len; i += 4) {
            uint32_t word = 0xFFFFFFFFUL;
            size_t rem = len - i;
            memcpy(&word, data + i, (rem >= 4) ? 4 : rem);

            uint32_t addr = FLASH_BASE_ADDR + ctx->bytes_written;
            mem_write_u32(FPEC_CR, FPEC_CR_PG);
            if (!mem_write_u32(addr, word) || !flash_wait_ready(100)) {
                snprintf(ctx->error, sizeof(ctx->error), "Ошибка записи 32-бит @ 0x%08lX", (unsigned long)addr);
                return false;
            }
            ctx->bytes_written += 4;
        }
    } else {
        // Классический режим STM32F1 / GD32 / APM32 / HK32 / AT32: запись по 16 бит
        for (size_t i = 0; i < len; i += 2) {
            uint16_t hword = 0xFFFFU;
            if (i + 1 < len) {
                hword = (uint16_t)data[i] | ((uint16_t)data[i + 1] << 8);
            } else {
                hword = (uint16_t)data[i] | 0xFF00U;
            }

            uint32_t addr = FLASH_BASE_ADDR + ctx->bytes_written;
            mem_write_u32(FPEC_CR, FPEC_CR_PG);
            if (!mem_write_u16(addr, hword) || !flash_wait_ready(100)) {
                snprintf(ctx->error, sizeof(ctx->error), "Ошибка записи 16-бит @ 0x%08lX", (unsigned long)addr);
                return false;
            }
            ctx->bytes_written += 2;
        }
    }

    mem_write_u32(FPEC_CR, 0);
    return true;
}

bool swd_flasher_finish(swd_flash_ctx_t *ctx) {
    if (!ctx->active) return false;
    mem_write_u32(FPEC_CR, FPEC_CR_LOCK);

    // Снимаем остановку ядра и выполняем программный сброс целевого МК (SYSRESETREQ)
    mem_write_u32(DHCSR_ADDR, 0xA05F0000UL);
    mem_write_u32(AIRCR_ADDR, 0x05FA0004UL);

    ctx->active = false;
    if (g_swd_mutex) xSemaphoreGive(g_swd_mutex);
    ESP_LOGI(TAG, "Target flashed & reset! Written %lu bytes.", (unsigned long)ctx->bytes_written);
    return true;
}

void swd_flasher_abort(swd_flash_ctx_t *ctx) {
    if (ctx->active) {
        mem_write_u32(FPEC_CR, FPEC_CR_LOCK);
        ctx->active = false;
        if (g_swd_mutex) xSemaphoreGive(g_swd_mutex);
    }
}
