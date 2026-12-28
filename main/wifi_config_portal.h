#pragma once

// Инициализация Wi-Fi с чтением настроек из NVS.
// Если плата не подключилась за 10 секунд или зажата кнопка BOOT (GPIO9),
// поднимается точка доступа "Wireless-DAP-Setup" с веб-страницей http://192.168.4.1
void wifi_portal_init(void);
