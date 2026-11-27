# ESP32-C6 route-recovery test — 1.0.2-c6-test

Only for WeAct ESP32C6-N4 MINI running the C6 kettle bridge with the two-slot
OTA partition layout. NOT for ESP32-C5. NOT a validated stable release.
The older C5 files elsewhere in this repository are unchanged. They are not C6 images.

`ota.bin` is a signed application image (1839104 bytes), not a full flash image.
SHA256: `bae9ae65ff779d2e069b6b41f0f194f6caf157d195f9ef7ffdd232de115f88d6`.
Built with ESP-IDF 5.5.6 and esp-zigbee-lib 2.0.5. The signing private key is
deliberately not distributed. No Wi-Fi credentials or network pairing data are
included in this directory.

Experimental recovery deletes only the local route to coordinator 0x0000,
announces the device and sends current temperature/power reports. Triggered by
two failed report confirmations, routing error signals, or over 90 seconds
without the Homey heartbeat (only after receiving that heartbeat once).
Attempts are limited to once per minute and suppressed during OTA.
The repair path does NOT leave/rejoin the network, restart the stack or MCU,
erase NVS, or issue commands to the kettle. Existing normal commissioning and
manual BOOT reset operations remain unchanged.

Important limitation: `ezb_nwk_route_delete` is an Espressif test API; rebuilding
the outgoing route does not guarantee repair of Homey's reverse route.
This exact signed image was installed via Wi-Fi OTA during the 7–8 November
2026 test session. OTA completed and Zigbee replies returned, but the subsequent
lamp-power-loss test FAILED to restore Homey → ESP connectivity. See
[TEST_RESULTS.md](TEST_RESULTS.md). This is NOT a validated route-recovery fix.

BLE kettle/protocol implementation is unchanged. Board RGB still turns off
after 10 minutes uptime. Router max_children defaults to 0; USB `children N`
override remains available. Wi-Fi is off except during explicitly started OTA.
Diagnostics no longer claim a direct route merely because Homey is a neighbor:
an absent active route is reported as unknown (0xffff).

Saving Wi-Fi credentials and OTA URL in Homey only configures the update.
The separate update button starts download/install and reboots the MCU.

## Статус публикации (27 ноября 2026)

Эта сборка синхронизирована в основную ветку без изменения исходников и бинарника.
Она соответствует последней установленной нами версии, а не новому исправлению.
[Подробный результат теста](TEST_RESULTS.md). Прошивка не обновляется от открытия
этой страницы или сохранения настроек: OTA запускается отдельной командой.
Для первой установки нужен полный образ с загрузчиком и таблицей разделов;
`ota.bin` для этого не подходит. Перепрошивка этой же версии через штатный OTA
отклоняется проверкой версии. Ключ подписи и Wi-Fi-пароли не публикуются.
