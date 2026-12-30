// SPDX-License-Identifier: BSD-3-Clause

#include "ota_mode.h"

#include <stdio.h>

#include "hardware/watchdog.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

#include "app.h"
#include "net/dhcpserver.h"
#include "net/server.h"

#define IDLE_TIMEOUT_MS (10 * 60 * 1000)
#define WATCHDOG_MS 8000
#define LOOP_MS 50

static void __attribute__((noreturn)) restart(const char *why)
{
	printf("Update mode ends: %s\n", why);
	watchdog_reboot(0, 0, 10);
	for ( ;; ) {
		tight_loop_contents();
	}
}

// Two short flashes per second
static bool led_pattern(uint32_t ms)
{
	ms %= 1000;
	return ms < 100 || (ms >= 200 && ms < 300);
}

void ota_mode_run(void)
{
	watchdog_enable(WATCHDOG_MS, true);
	printf("Update mode, Wi-Fi '%s'\n", OTA_WIFI_SSID);

	if (cyw43_arch_init()) {
		restart("the Wi-Fi chip does not work");
	}
	cyw43_arch_enable_ap_mode(OTA_WIFI_SSID, OTA_WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
	// No power saving, it makes the connection slow
	cyw43_wifi_pm(&cyw43_state, 0xa11140);

	static dhcp_server_t dhcp;
	static struct ota_http_info info;
	ip_addr_t address, mask;
	// The Wi-Fi driver's default for access points
	IP4_ADDR(ip_2_ip4(&address), 192, 168, 4, 1);
	IP4_ADDR(ip_2_ip4(&mask), 255, 255, 255, 0);
	info = (struct ota_http_info){ .version = ota_app_version(), .slot = ota_app_slot() };

	cyw43_arch_lwip_begin();
	dhcp_server_init(&dhcp, &address, &mask);
	bool started = ota_server_start(&info);
	cyw43_arch_lwip_end();
	if (!started) {
		restart("the web server did not start");
	}
	printf("Open http://192.168.4.1\n");

	// The network runs in interrupts
	for ( ;; ) {
		watchdog_update();
		cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led_pattern(to_ms_since_boot(get_absolute_time())));
		sleep_ms(LOOP_MS);

		cyw43_arch_lwip_begin();
		bool wants_restart = ota_server_wants_restart();
		uint32_t idle_ms = ota_server_idle_ms();
		cyw43_arch_lwip_end();
		if (wants_restart) {
			restart("done");
		}
		if (idle_ms > IDLE_TIMEOUT_MS) {
			restart("nobody used it");
		}
	}
}
