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
	bool (*clock_result)(char *msg, size_t msg_n);
	void (*quit)(void);
} ui_config_t;

enum {
	UI_KEY_UP = 0x100,
	UI_KEY_DOWN,
	UI_KEY_LEFT,
	UI_KEY_RIGHT,
	UI_KEY_ENTER,
	UI_KEY_ESC,
	UI_KEY_TAB,
	UI_KEY_BACKTAB,
	UI_KEY_PGUP,
	UI_KEY_PGDN,
	UI_KEY_ZOOM_IN,
	UI_KEY_ZOOM_OUT,
	UI_KEY_OTHER,
};

void ui_start(const ui_config_t *cfg, ui_snapshot_fn snapshot);
void ui_wheel(int steps, int32_t x, int32_t y);
void ui_key(int key);
void ui_stop(void);
