#pragma once
// UART0 is exclusively framed binary; application text must not share it.
#define ROBOT_PRINT(...) ((void)0)
#define ROBOT_PRINTLN(...) ((void)0)
#define ROBOT_PRINTF(...) ((void)0)
