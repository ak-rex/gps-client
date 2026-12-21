#pragma once

#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef int (*source_feed_fn)(const uint8_t *data, size_t len);
typedef void (*source_found_fn)(const char *port, int baud);

typedef struct {
	const char *device;
	int baud;
	const char *gpsd;
	const char *file;
	double speed;
	const char *saved_port;
	int saved_baud;
	source_feed_fn feed;
	source_found_fn found;
	volatile sig_atomic_t *stop;
} source_opts_t;

bool source_start(const source_opts_t *opts);
void source_stop(void);
void source_status(char *out, size_t n);
bool source_live(void);
int source_write(const uint8_t *data, size_t len);
