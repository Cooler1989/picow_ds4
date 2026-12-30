// SPDX-License-Identifier: BSD-3-Clause
// Requests to the update page: normal ones cut at every place, and garbage

#include "../../ota/net/http.h"
#include "sim_flash.h"

static const struct ota_http_info info = { .version = "test 1", .slot = 0 };
static struct ota_http http;
static char answer[10000];

// Sends the request in two parts, returns the answer
static const char *request(const char *text, size_t size, size_t split)
{
	size_t used = 0;

	ota_http_open(&http, &info);
	ota_http_input(&http, text, split);
	ota_http_input(&http, text + split, size - split);
	for (unsigned int i = 0; i < http.outputs; i++) {
		CHECK(used + http.output[i].size < sizeof(answer));
		memcpy(answer + used, http.output[i].data, http.output[i].size);
		used += http.output[i].size;
	}
	answer[used] = '\0';
	return answer;
}

static void check(const char *text, const char *start, const char *contains, bool restart)
{
	for (size_t split = 0; split <= strlen(text); split++) {
		const char *got = request(text, strlen(text), split);
		if (strncmp(got, start, strlen(start)) != 0 || strstr(got, contains) == NULL ||
		    http.restart != restart) {
			fprintf(stderr, "split at %zu:\n%s\ngave:\n%s\n", split, text, got);
			exit(1);
		}
		ota_http_close(&http);
	}
}

static void test_requests(void)
{
	check("GET / HTTP/1.1\r\n\r\n", "HTTP/1.1 200 OK\r\n", "<title>Car update", false);
	check("GET /status HTTP/1.1\r\nHost: x\r\n\r\n", "HTTP/1.1 200 ", "\"version\":\"test 1\"", false);
	check("GET /statusx HTTP/1.1\r\n\r\n", "HTTP/1.1 404 ", "error", false);
	check("DELETE / HTTP/1.1\r\n\r\n", "HTTP/1.1 404 ", "error", false);
	check("GET /cancel HTTP/1.1\r\nX-OTA: 1\r\n\r\n", "HTTP/1.1 404 ", "error", false);
	check("POST /cancel HTTP/1.1\r\n\r\n", "HTTP/1.1 403 ", "X-OTA", false);
	check("POST /cancel HTTP/1.1\r\nx-ota: 1\r\n\r\n", "HTTP/1.1 200 ", "Restarting", true);
	check("POST /cancel HTTP/1.1\r\nX-OTA: 1\r\nContent-Length: 3\r\n\r\nabc", "HTTP/1.1 200 ", "ok", true);
	check("POST /update HTTP/1.1\r\nX-OTA: 1\r\n\r\n", "HTTP/1.1 411 ", "error", false);
	check("POST /update HTTP/1.1\r\nX-OTA: 1\r\nContent-Length: -1\r\n\r\n", "HTTP/1.1 411 ", "error", false);
	check("POST /update HTTP/1.1\r\nX-OTA: 1\r\nContent-Length: 0\r\n\r\n", "HTTP/1.1 400 ", "not an update", false);
	check("POST /update HTTP/1.1\r\nX-OTA: 1\r\nContent-Length: 4294967297\r\n\r\n", "HTTP/1.1 413 ", "error", false);
	check("POST /update HTTP/1.1\r\nX-OTA: 1\r\nContent-Length: 4\r\nExpect: 100-continue\r\n\r\nabcd",
			"HTTP/1.1 100 Continue\r\n\r\nHTTP/1.1 400 ", "not an update", false);
}

// Pieces of requests in random order, and damaged ones
static void test_garbage(void)
{
	static const char *const pieces[] = {
		"GET ", "POST ", "/", "/update", "/status ", "/cancel ", " HTTP/1.1", "\r\n", "\r\n\r\n",
		"Content-Length: ", "4096", "99999999999", "X-OTA: 1", "Expect: 100-continue", ":", "\n",
		"DS4OTA1", "\r", " ",
	};
	static char text[3000];

	srand(1);
	for (unsigned int i = 0; i < 200000; i++) {
		size_t size = 0;
		unsigned int count = 1 + rand() % 40;
		while (count-- > 0 && size < 2000) {
			if (rand() % 8 == 0) {
				text[size++] = rand();
				continue;
			}
			const char *piece = pieces[rand() % (sizeof(pieces) / sizeof(pieces[0]))];
			memcpy(text + size, piece, strlen(piece));
			size += strlen(piece);
		}
		request(text, size, rand() % (size + 1));
		CHECK(http.outputs <= OTA_HTTP_OUTPUTS);
		ota_http_close(&http);
	}
}

int main(void)
{
	sim_reset();
	test_requests();
	test_garbage();
	printf("http: ok\n");
	return 0;
}
