#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef enum {
    SWD_PROFILE_1KB_16BIT = 0, // STM32F1/F0, GD32F1, APM32, HK32, AT32 <=128KB
    SWD_PROFILE_2KB_16BIT = 1, // STM32F1/F3, GD32F1/F3, APM32, AT32 >=256KB
    SWD_PROFILE_2KB_32BIT = 2, // Nationstech N32G45x / N32G43x / N32L40x
} swd_flash_profile_t;

typedef struct {
    bool connected;
    uint32_t dpidr;         // ID отладочного порта SWD
    uint32_t cpuid;         // Регистр CPUID (0xE000ED00)
    uint32_t dbgmcu_id;     // DEV_ID / REV_ID (0xE0042000)
    uint16_t flash_kb;      // Объём Flash в КБ (из заводской сигнатуры)
    bool rdp_locked;        // Флаг блокировки чтения памяти (RDP)
    char core_name[24];     // Название ядра (Cortex-M0 / M3 / M4 и т.д.)
    char family_hint[48];   // Подсказка по семейству и рекомендуемому профилю
} swd_target_info_t;

typedef struct {
    swd_flash_profile_t profile;
    uint32_t total_size;
    uint32_t erased_pages;
    uint32_t bytes_written;
    uint32_t dpidr;
    bool active;
    char error[96];
} swd_flash_ctx_t;

// Полный опрос целевого МК по SWD (возвращает true, если чип отвечает)
bool swd_flasher_probe(swd_target_info_t *info);

// Пошаговая прошивка по потоку из HTTP POST:
bool swd_flasher_begin(swd_flash_ctx_t *ctx, swd_flash_profile_t profile, uint32_t total_size);
bool swd_flasher_write(swd_flash_ctx_t *ctx, const uint8_t *data, size_t len);
bool swd_flasher_finish(swd_flash_ctx_t *ctx);
void swd_flasher_abort(swd_flash_ctx_t *ctx);

