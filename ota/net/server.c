// SPDX-License-Identifier: BSD-3-Clause

#include "server.h"

#include "lwip/sys.h"
#include "lwip/tcp.h"

// Browsers open some more than they use
#define CONNECTIONS 4
// Without any data, e.g. because the phone is gone
#ifndef CONNECTION_TIMEOUT_S
#define CONNECTION_TIMEOUT_S 15
#endif
// Let the answer get through before a restart
#define RESTART_DELAY_MS 1500

struct connection {
	struct tcp_pcb *pcb; // NULL: free
	struct ota_http http;
	unsigned int output;  // being sent
	size_t output_sent;   // of that one
	uint32_t unacked;
	uint8_t idle_s;
};

static struct connection connections[CONNECTIONS];
static const struct ota_http_info *server_info;
static uint32_t last_activity;
static bool restarting;
static uint32_t restart_since;

static void release(struct connection *connection)
{
	if (connection->http.restart && !restarting) {
		restarting = true;
		restart_since = sys_now();
	}
	ota_http_close(&connection->http);
	connection->pcb = NULL;
}

// Returns what a callback has to return
static err_t disconnect(struct connection *connection, bool abort)
{
	struct tcp_pcb *pcb = connection->pcb;

	tcp_arg(pcb, NULL);
	tcp_recv(pcb, NULL);
	tcp_sent(pcb, NULL);
	tcp_poll(pcb, NULL, 0);
	tcp_err(pcb, NULL);
	release(connection);
	if (abort || tcp_close(pcb) != ERR_OK) {
		tcp_abort(pcb);
		return ERR_ABRT;
	}
	return ERR_OK;
}

static err_t send_output(struct connection *connection)
{
	struct ota_http *http = &connection->http;

	while (connection->output < http->outputs) {
		const char *data = http->output[connection->output].data + connection->output_sent;
		size_t left = http->output[connection->output].size - connection->output_sent;
		size_t part = tcp_sndbuf(connection->pcb);
		if (part > left) {
			part = left;
		}
		// lwIP copies it into its small heap (LWIP_NETIF_TX_SINGLE_PBUF), where
		// a large piece would never fit
		if (part > TCP_MSS) {
			part = TCP_MSS;
		}
		if (part == 0 || tcp_write(connection->pcb, data, part, 0) != ERR_OK) {
			break; // continues when something was acknowledged
		}
		connection->unacked += part;
		connection->output_sent += part;
		if (part == left) {
			connection->output++;
			connection->output_sent = 0;
		}
	}
	tcp_output(connection->pcb);

	if (http->state == OTA_HTTP_ANSWERED && connection->output == http->outputs &&
	    connection->unacked == 0) {
		return disconnect(connection, false);
	}
	return ERR_OK;
}

static void activity(struct connection *connection)
{
	connection->idle_s = 0;
	last_activity = sys_now();
}

static err_t on_receive(void *arg, struct tcp_pcb *pcb, struct pbuf *data, err_t error)
{
	struct connection *connection = arg;
	(void)error;

	if (data == NULL) {
		// The other end closed. That may come before our answer is out.
		return connection->http.state == OTA_HTTP_ANSWERED ?
			ERR_OK : disconnect(connection, false);
	}
	activity(connection);
	for (struct pbuf *part = data; part != NULL; part = part->next) {
		ota_http_input(&connection->http, part->payload, part->len);
	}
	tcp_recved(pcb, data->tot_len);
	pbuf_free(data);
	return send_output(connection);
}

static err_t on_sent(void *arg, struct tcp_pcb *pcb, u16_t size)
{
	struct connection *connection = arg;
	(void)pcb;

	activity(connection);
	connection->unacked -= size;
	return send_output(connection);
}

// About once per second
static err_t on_poll(void *arg, struct tcp_pcb *pcb)
{
	struct connection *connection = arg;
	(void)pcb;

	if (++connection->idle_s >= CONNECTION_TIMEOUT_S) {
		return disconnect(connection, true);
	}
	return send_output(connection);
}

// lwIP has already freed the pcb
static void on_error(void *arg, err_t error)
{
	(void)error;
	release(arg);
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t error)
{
	(void)arg;
	if (error != ERR_OK || pcb == NULL) {
		return ERR_VAL;
	}

	for (unsigned int i = 0; i < CONNECTIONS; i++) {
		struct connection *connection = &connections[i];
		if (connection->pcb != NULL) {
			continue;
		}
		*connection = (struct connection){ .pcb = pcb };
		ota_http_open(&connection->http, server_info);
		tcp_arg(pcb, connection);
		tcp_recv(pcb, on_receive);
		tcp_sent(pcb, on_sent);
		tcp_err(pcb, on_error);
		tcp_poll(pcb, on_poll, 2);
		return ERR_OK;
	}
	tcp_abort(pcb);
	return ERR_ABRT;
}

bool ota_server_start(const struct ota_http_info *info)
{
	struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);

	server_info = info;
	last_activity = sys_now();
	if (pcb == NULL || tcp_bind(pcb, IP_ANY_TYPE, 80) != ERR_OK) {
		return false;
	}
	pcb = tcp_listen_with_backlog(pcb, CONNECTIONS);
	if (pcb == NULL) {
		return false;
	}
	tcp_accept(pcb, on_accept);
	return true;
}

bool ota_server_wants_restart(void)
{
	return restarting && sys_now() - restart_since >= RESTART_DELAY_MS;
}

uint32_t ota_server_idle_ms(void)
{
	return sys_now() - last_activity;
}
