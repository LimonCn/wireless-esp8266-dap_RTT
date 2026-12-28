#pragma once
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// Общий мьютекс для защиты SWD между elaphureLink и RTT Telnet
extern SemaphoreHandle_t g_swd_mutex;

// Запуск Telnet-сервера RTT на указанном TCP-порту (по умолчанию 9090)
void rtt_telnet_start(uint16_t port, uint32_t ram_start, uint32_t ram_size);
