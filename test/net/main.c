// SPDX-License-Identifier: BSD-3-Clause
// The update mode's network side on this computer: the same web and DHCP
// server and the same lwIP as in the car, on a virtual network card (tap0),
// writing into a simulated flash.
//
//   net_server            serve until the car would restart, or killed
//   net_server make DIR   write test images for tools/ota_image.py pack

#include <signal.h>

#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"
#include "netif/tapif.h"

#include "../../ota/image.h"
#include "../../ota/net/dhcpserver.h"
#include "../../ota/net/server.h"
#include "../../ota/select.h"
#include "../host/sim_flash.h"

#define IMAGE_SIZE 420000 // like the car's

static uint8_t image[OTA_PAGE_SIZE + IMAGE_SIZE];

static void write_images(const char *directory)
{
	for (unsigned int slot = 0; slot < 2; slot++) {
		char path[500];
		snprintf(path, sizeof(path), "%s/%c.slot.bin", directory, 'a' + slot);
		sim_make_image(image, slot, IMAGE_SIZE, 7);
		FILE *out = fopen(path, "wb");
		CHECK(out != NULL && fwrite(image, 1, sizeof(image), out) == sizeof(image));
		CHECK(fclose(out) == 0);
	}
}

int main(int argc, char **argv)
{
	if (argc == 3) {
		write_images(argv[2]);
		return 0;
	}

	sim_reset();
	sim_put_image(0, 5000, 1);

	static struct netif netif;
	ip_addr_t address, mask, host;
	IP4_ADDR(ip_2_ip4(&address), 192, 168, 4, 1);
	IP4_ADDR(ip_2_ip4(&mask), 255, 255, 255, 0);
	IP4_ADDR(ip_2_ip4(&host), 0, 0, 0, 0);
	lwip_init();
	netif_add(&netif, ip_2_ip4(&address), ip_2_ip4(&mask), ip_2_ip4(&host), NULL,
			tapif_init, ethernet_input);
	netif_set_default(&netif);
	netif_set_up(&netif);

	static dhcp_server_t dhcp;
	dhcp_server_init(&dhcp, &address, &mask);
	static const struct ota_http_info info = { .version = "test 1", .slot = 0 };
	CHECK(ota_server_start(&info));
	printf("serving\n");
	fflush(stdout);

	while (!ota_server_wants_restart()) {
		tapif_select(&netif);
		sys_check_timeouts();
	}

	struct ota_choice choice = ota_select();
	if (choice.slot == 1) {
		sim_make_image(image, 1, IMAGE_SIZE, 7);
		CHECK(memcmp(sim_flash + OTA_SLOT_B_OFFSET, image, sizeof(image)) == 0);
	}
	printf("restart: slot %c%s\n", 'A' + choice.slot, choice.trial ? ", on trial" : "");
	return 0;
}
