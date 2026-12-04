#include "power_guard.h"

#include <stdio.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(power_guard, LOG_LEVEL_INF);

/* UART configured through the power-guard-uart devicetree alias. */
#define GUARD_UART DEVICE_DT_GET(DT_ALIAS(power_guard_uart))

/*
 * EXAMPLE LIMITS ONLY.
 * Replace these after checking your motor and driver specifications.
 * All values are in milliamps.
 */
#define CURRENT_LIMIT_0_MA 5000
#define CURRENT_LIMIT_1_MA 5000
#define CURRENT_LIMIT_2_MA 5000
#define CURRENT_LIMIT_3_MA 5000

#define UART_TIMEOUT_MS 300
#define STARTUP_TIMEOUT_MS 1000
#define UART_BUFFER_SIZE 80

static const int current_limits[4] = {
    CURRENT_LIMIT_0_MA,
    CURRENT_LIMIT_1_MA,
    CURRENT_LIMIT_2_MA,
    CURRENT_LIMIT_3_MA
};

static atomic_t fault_latched = ATOMIC_INIT(0);
static atomic_t first_valid_frame = ATOMIC_INIT(0);

static int64_t boot_time_ms;
static int64_t last_frame_ms;

/* Check the protection state from main.c. */
bool power_guard_is_tripped(void)
{
    if (!atomic_get(&first_valid_frame)) {
        return true;
    }

    return atomic_get(&fault_latched) != 0;
}

/* Faults remain latched until an intentional reset/reboot. */
void power_guard_trip(const char *reason)
{
    if (atomic_cas(&fault_latched, 0, 1)) {
        LOG_ERR("POWER GUARD TRIPPED: %s", reason);
    }
}

/*
 * Expected message:
 *
 * S,1200,1450,980,2100
 *
 * The four values are current in milliamps.
 */
static bool parse_current_frame(char *line, int current_ma[4])
{
    int consumed = 0;

    int count = sscanf(line, "S,%d,%d,%d,%d%n",
                       &current_ma[0],
                       &current_ma[1],
                       &current_ma[2],
                       &current_ma[3],
                       &consumed);

    if (count != 4 || consumed <= 0 || line[consumed] != '\0') {
        return false;
    }

    return true;
}

static void process_current_frame(char *line)
{
    int current_ma[4] = {0};

    if (strcmp(line, "ERR") == 0) {
        power_guard_trip("Pico sensor error");
        return;
    }

    if (!parse_current_frame(line, current_ma)) {
        power_guard_trip("Invalid Pico UART message");
        return;
    }

    for (int i = 0; i < 4; i++) {
        if (current_ma[i] < 0 || current_ma[i] > 100000) {
            power_guard_trip("Invalid current value");
            return;
        }

        if (current_ma[i] > current_limits[i]) {
            LOG_ERR("Channel %d: %d mA; limit: %d mA",
                    i, current_ma[i], current_limits[i]);

            power_guard_trip("Overcurrent detected");
            return;
        }
    }

    last_frame_ms = k_uptime_get();

    if (!atomic_get(&fault_latched)) {
        atomic_set(&first_valid_frame, 1);
    }
}

/* Dedicated Zephyr thread to receive Pico data. */
static void power_guard_thread(void *arg1,
                               void *arg2,
                               void *arg3)
{
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    const struct device *uart = GUARD_UART;

    if (!device_is_ready(uart)) {
        power_guard_trip("Power guard UART is not ready");
        return;
    }

    char line[UART_BUFFER_SIZE];
    size_t index = 0;
    uint8_t byte;

    boot_time_ms = k_uptime_get();
    last_frame_ms = boot_time_ms;

    LOG_INF("Pico current protection receiver started");

    while (1) {

        /* Read all currently available UART bytes. */
        while (uart_poll_in(uart, &byte) == 0) {

            if (byte == '\r') {
                continue;
            }

            if (byte == '\n') {
                line[index] = '\0';

                if (index > 0) {
                    process_current_frame(line);
                }

                index = 0;
                continue;
            }

            if (index < UART_BUFFER_SIZE - 1) {
                line[index++] = (char)byte;
            } else {
                index = 0;
                power_guard_trip("UART message too long");
            }
        }

        int64_t now = k_uptime_get();

        /* Require a valid first reading after startup. */
        if (!atomic_get(&first_valid_frame)) {

            if ((now - boot_time_ms) > STARTUP_TIMEOUT_MS) {
                power_guard_trip("No initial Pico reading");
            }

        } else {

            /* Detect disconnected Pico or UART failure. */
            if ((now - last_frame_ms) > UART_TIMEOUT_MS) {
                power_guard_trip("Pico communication timeout");
            }
        }

        k_sleep(K_MSEC(2));
    }
}

#define POWER_GUARD_STACK_SIZE 1024
#define POWER_GUARD_PRIORITY 4

K_THREAD_DEFINE(power_guard_tid,
                POWER_GUARD_STACK_SIZE,
                power_guard_thread,
                NULL, NULL, NULL,
                POWER_GUARD_PRIORITY,
                0,
                0);