// SPDX-License-Identifier: BSD-3-Clause

#include "http.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "../layout.h"
#include "../writer.h"
#include "page.h" // made from page.html

#define MAX_FILE_SIZE (OTA_PAGE_SIZE + OTA_SLOT_COUNT * OTA_SLOT_SIZE)

// There is only one slot to write to
static struct ota_writer writer;
static struct ota_http *writer_owner;

void ota_http_open(struct ota_http *http, const struct ota_http_info *info)
{
	memset(http, 0, sizeof(*http));
	http->info = info;
}

void ota_http_close(struct ota_http *http)
{
	if (writer_owner == http) {
		writer_owner = NULL;
	}
	http->state = OTA_HTTP_ANSWERED;
}

static void add_output(struct ota_http *http, const char *data, size_t size)
{
	http->output[http->outputs].data = data;
	http->output[http->outputs].size = size;
	http->outputs++;
}

static const char *status_text(int status)
{
	switch (status) {
	case 200: return "OK";
	case 400: return "Bad Request";
	case 403: return "Forbidden";
	case 404: return "Not Found";
	case 409: return "Conflict";
	case 411: return "Length Required";
	case 413: return "Content Too Large";
	default: return "Request Header Fields Too Large"; // 431
	}
}

static void answer(struct ota_http *http, int status, const char *type,
		const char *body, size_t size)
{
	int head = snprintf(http->head, sizeof(http->head),
			"HTTP/1.1 %d %s\r\n"
			"Content-Type: %s\r\n"
			"Content-Length: %u\r\n"
			"Cache-Control: no-store\r\n"
			"Connection: close\r\n\r\n",
			status, status_text(status), type, (unsigned int)size);
	add_output(http, http->head, head);
	add_output(http, body, size);
	http->state = OTA_HTTP_ANSWERED;
}

static void answer_result(struct ota_http *http, int status, const char *message)
{
	int size = snprintf(http->text, sizeof(http->text), "{\"%s\":\"%s\"}\n",
			status == 200 ? "ok" : "error", message);
	answer(http, status, "application/json", http->text, size);
}

// Answer when the whole body is there: a browser that is still sending would
// not show the answer
static void answer_after_body(struct ota_http *http, int status, const char *message)
{
	http->status = status;
	http->message = message;
}

static void body_complete(struct ota_http *http)
{
	if (http->uploading) {
		bool ok = ota_writer_finish(&writer);
		writer_owner = NULL;
		http->uploading = false;
		http->restart = ok;
		http->status = ok ? 200 : 400;
		http->message = ok ? "Installed, restarting" : writer.error;
	}
	answer_result(http, http->status, http->message);
}

static void body_input(struct ota_http *http, const uint8_t *data, size_t size)
{
	if (size > http->body_left) {
		size = http->body_left;
	}
	if (http->uploading) {
		ota_writer_data(&writer, data, size); // it remembers errors
	}
	http->body_left -= size;
	if (http->body_left == 0) {
		body_complete(http);
	}
}

// The value of a header, or NULL. request is one string with \r\n line ends.
static const char *find_header(const char *request, const char *name)
{
	const size_t length = strlen(name);

	for (const char *line = strstr(request, "\r\n"); line != NULL; line = strstr(line, "\r\n")) {
		line += 2;
		if (strncasecmp(line, name, length) == 0 && line[length] == ':') {
			const char *value = line + length + 1;
			while (*value == ' ' || *value == '\t') {
				value++;
			}
			return value;
		}
	}
	return NULL;
}

// Returns false if there is none, or something else than a number
static bool content_length(const char *request, uint32_t *length)
{
	const char *value = find_header(request, "Content-Length");
	uint32_t number = 0;

	if (value == NULL || *value < '0' || *value > '9') {
		return false;
	}
	for (; *value >= '0' && *value <= '9'; value++) {
		// Anything this large is refused anyway
		number = number > 100000000 ? number : number * 10 + (*value - '0');
	}
	*length = number;
	return *value == '\r' || *value == ' ';
}

static bool starts_with(const char *text, const char *start)
{
	return strncmp(text, start, strlen(start)) == 0;
}

static void post(struct ota_http *http, bool update)
{
	uint32_t length = 0;
	bool has_length = content_length(http->request, &length);

	if (length > MAX_FILE_SIZE) {
		answer_result(http, 413, "This is not an update file");
		return;
	}
	http->body_left = length;

	if (find_header(http->request, "X-OTA") == NULL) {
		answer_after_body(http, 403, "The X-OTA header is missing");
	} else if (!update) {
		http->restart = true;
		answer_after_body(http, 200, "Restarting");
	} else if (!has_length) {
		answer_after_body(http, 411, "The size is missing");
	} else if (writer_owner != NULL) {
		answer_after_body(http, 409, "Another update is running");
	} else {
		writer_owner = http;
		http->uploading = true;
		ota_writer_begin(&writer, http->info->slot, length); // it remembers errors
	}

	const char *expect = find_header(http->request, "Expect");
	if (length > 0 && expect != NULL && strncasecmp(expect, "100-continue", 12) == 0) {
		static const char go_on[] = "HTTP/1.1 100 Continue\r\n\r\n";
		add_output(http, go_on, sizeof(go_on) - 1);
	}

	http->state = OTA_HTTP_BODY;
	if (length == 0) {
		body_complete(http);
	}
}

static void handle_request(struct ota_http *http)
{
	const char *request = http->request;

	if (starts_with(request, "GET / ") || starts_with(request, "GET /?")) {
		answer(http, 200, "text/html; charset=utf-8", ota_page, sizeof(ota_page));
	} else if (starts_with(request, "GET /status ")) {
		int size = snprintf(http->text, sizeof(http->text),
				"{\"board\":\"picow_ds4\",\"version\":\"%s\",\"slot\":\"%c\"}\n",
				http->info->version, 'A' + http->info->slot);
		answer(http, 200, "application/json", http->text, size);
	} else if (starts_with(request, "POST /update ")) {
		post(http, true);
	} else if (starts_with(request, "POST /cancel ")) {
		post(http, false);
	} else {
		answer_result(http, 404, "Not found");
	}
}

void ota_http_input(struct ota_http *http, const void *data, size_t size)
{
	const char *next = data;

	while (size > 0 && http->state == OTA_HTTP_REQUEST) {
		if (http->request_size == sizeof(http->request) - 1) {
			answer_result(http, 431, "The request is too long");
			return;
		}
		http->request[http->request_size++] = *next++;
		size--;
		if (http->request_size >= 4 &&
		    memcmp(http->request + http->request_size - 4, "\r\n\r\n", 4) == 0) {
			http->request[http->request_size] = '\0';
			handle_request(http);
		}
	}
	if (size > 0 && http->state == OTA_HTTP_BODY) {
		body_input(http, (const uint8_t *)next, size);
	}
}
