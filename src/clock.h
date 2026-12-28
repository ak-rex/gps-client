#pragma once

#include <stdbool.h>
#include <stddef.h>

int clock_set(double epoch, char *msg, size_t msg_n);
bool clock_result(char *msg, size_t msg_n);
