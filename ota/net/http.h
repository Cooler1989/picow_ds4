// SPDX-License-Identifier: BSD-3-Clause
// The update page and the upload, without the network: takes what a browser
// sends on one connection, and says what to answer. One request per connection.
//
//   GET  /         the page
//   GET  /status   {"board":...,"version":...,"slot":...}
//   POST /update   an update file as the plain body
//   POST /cancel   restart without an update
//
// The POST requests need the header "X-OTA: 1". A web page of somebody else
// cannot send that, should one be open in the same browser.

#ifndef OTA_HTTP_H
#define OTA_HTTP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define OTA_HTTP_OUTPUTS 3

struct ota_http_info {
	const char *version;
	unsigned int slot; // the running one
};

struct ota_http {
	const struct ota_http_info *info;
	enum { OTA_HTTP_REQUEST, OTA_HTTP_BODY, OTA_HTTP_ANSWERED } state;
	bool uploading; // this connection owns the writer
	bool restart;   // restart once the answer is sent
	uint32_t body_left;

	int status; // decided, but the body has to be received first; 0: not yet
	const char *message;

	char request[1024];
	size_t request_size;

	// To send, in this order. Nothing changes in it once it is added.
	struct {
		const char *data;
		size_t size;
	} output[OTA_HTTP_OUTPUTS];
	unsigned int outputs;
	char head[200];
	char text[200];
};

void ota_http_open(struct ota_http *http, const struct ota_http_info *info);
void ota_http_input(struct ota_http *http, const void *data, size_t size);
// Always call this in the end. An unfinished upload is given up.
void ota_http_close(struct ota_http *http);

#endif // OTA_HTTP_H
