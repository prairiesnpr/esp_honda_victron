#pragma once
#include <stdbool.h>

void board_hw_init(void);
void board_hw_set_led(bool on);
const char *board_hw_name(void);
