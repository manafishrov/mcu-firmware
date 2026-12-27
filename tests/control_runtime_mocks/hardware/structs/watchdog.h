#include "runtime_mock_sdk.h"

static struct {
    uint32_t scratch[8];
} mock_watchdog;
#define watchdog_hw (&mock_watchdog)
