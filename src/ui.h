#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "gnss.h"

typedef void (*ui_snapshot_fn)(gnss_t *out, char *source, size_t source_n, bool *live);

typedef struct {
	const char *app;
	char maps_dir[512];
	char style[64];
	char tracks_dir[512];
	bool (*tile_source)(const char *style);
	bool (*tile_carto)(const char *style);
	void (*tile_want)(const char *style, int z, int x, int y);
	unsigned (*tile_landed)(void);
	int (*set_clock)(double epoch, char *msg, size_t msg_n);
} ui_config_t;

void ui_start(const ui_config_t *cfg, ui_snapshot_fn snapshot);
void ui_wheel(int steps, int32_t x, int32_t y);
void ui_stop(void);
