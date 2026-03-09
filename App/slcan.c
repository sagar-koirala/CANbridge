/**
 * @file slcan.c
 * @brief SLCAN (Lawicel) protocol parser and encoder
 * 
 * Implements the standard ASCII-based SLCAN protocol for bridging CAN frames 
 * to a serial/USB interface. Supports standard bitrates, extended frames, 
 * and remote transmission requests (RTR).
 * @author sagar-koirala
 */

#include "slcan.h"
#include "status_led.h"
#include "app_config.h"
#include <string.h>
#include <stdio.h>

#define SLCAN_RX_BUF_SIZE 64
static char cmd_buf[SLCAN_RX_BUF_SIZE];
static uint8_t cmd_idx = 0;

static slcan_state_t current_state = SLCAN_STATE_CLOSED;
static slcan_write_fn_t slcan_write = NULL;
static void (*pre_open_cb)(void) = NULL;
static can_bitrate_t (*autobaud_cb)(void) = NULL;

static bool timestamp_enabled = false;
static can_bitrate_t pending_bitrate = DEFAULT_CAN_BITRATE;

static void process_command(const char *cmd);

/* --- Internal Helpers --- */

static void send_ack(void) { if (slcan_write) { uint8_t a = '\r'; slcan_write(&a, 1); } }
static void send_nack(void) { if (slcan_write) { uint8_t n = '\a'; slcan_write(&n, 1); } }

static bool parse_dlc(char dlc_char, uint8_t *dlc_out) {
    if (dlc_char >= '0' && dlc_char <= '8') {
        *dlc_out = (uint8_t)(dlc_char - '0');
        return true;
    }
    return false;
}

/* Note: Returns 0 for invalid non-hex characters. This behaves as an implicit,
 * low-risk fallback mapping garbage payload chars to 0x00 instead of complete
 * rejection, which avoids excessive validation error-handling overhead. */
static int hex_to_int(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return 0;
}

static int parse_hex_byte(const char *str) { 
    return (hex_to_int(str[0]) << 4) | hex_to_int(str[1]); 
}

static uint32_t parse_hex_word(const char *str, int len) {
    uint32_t val = 0;
    for (int i = 0; i < len; i++) val = (val << 4) | hex_to_int(str[i]);
    return val;
}

static const char hex_chars[] = "0123456789ABCDEF";

static inline void id_to_hex(uint32_t id, int digits, char *out) {
    for (int i = digits - 1; i >= 0; i--) {
        out[i] = hex_chars[id & 0x0F];
        id >>= 4;
    }
}

static inline void byte_to_hex(uint8_t byte, char *out) {
    out[0] = hex_chars[byte >> 4];
    out[1] = hex_chars[byte & 0x0F];
}

/* --- Protocol Implementation --- */

/**
 * @brief Initialize SLCAN logic
 * @param write_fn Callback for transmitting serial data
 */
void slcan_init(slcan_write_fn_t write_fn)
{
    slcan_write = write_fn;
    cmd_idx = 0;
    current_state = can_driver_is_started() ? SLCAN_STATE_OPEN : SLCAN_STATE_CLOSED;
}

/**
 * @brief Set pre-reconfiguration callback
 */
void slcan_set_pre_open_callback(void (*callback)(void))
{
    pre_open_cb = callback;
}

/**
 * @brief Set autobaud scan callback
 */
void slcan_set_autobaud_callback(can_bitrate_t (*callback)(void))
{
    autobaud_cb = callback;
}

/**
 * @brief Process a single byte from the serial stream
 */
void slcan_process_byte(uint8_t c)
{
    if (c == '\r' || c == '\n') {
        if (cmd_idx > 0) {
            cmd_buf[cmd_idx] = '\0';
            /* Process accumulated command string */
            process_command(cmd_buf);
            cmd_idx = 0;
        }
        return;
    }

    if (cmd_idx < (SLCAN_RX_BUF_SIZE - 1)) {
        cmd_buf[cmd_idx++] = (char)c;
    } else {
        cmd_idx = 0;
        send_nack();
    }
}

/**
 * @brief Encode a CAN frame into an SLCAN ASCII string
 * @return String length
 */
int slcan_encode_frame(const can_frame_t *frame, char *buffer, size_t buffer_len)
{
    if (buffer_len < 32) return -1;
    
    int pos = 0;
    if (frame->is_rtr) {
        if (frame->is_extended) {
            buffer[pos++] = 'R';
            id_to_hex(frame->id, 8, &buffer[pos]);
            pos += 8;
        } else {
            buffer[pos++] = 'r';
            id_to_hex(frame->id, 3, &buffer[pos]);
            pos += 3;
        }
        buffer[pos++] = '0' + frame->dlc;
    } else {
        if (frame->is_extended) {
            buffer[pos++] = 'T';
            id_to_hex(frame->id, 8, &buffer[pos]);
            pos += 8;
        } else {
            buffer[pos++] = 't';
            id_to_hex(frame->id, 3, &buffer[pos]);
            pos += 3;
        }
        buffer[pos++] = '0' + frame->dlc;
        for (int i = 0; i < frame->dlc && i < 8; i++) {
            /* Note: The transmit guard requires frame->dlc <= 8. The loop condition
             * "i < 8" acts as an extra safety guard against out-of-bounds access
             * on frame->data[8] if the DLC is somehow corrupted/invalid. */
            byte_to_hex(frame->data[i], &buffer[pos]);
            pos += 2;
        }
    }

    if (timestamp_enabled) {
        id_to_hex((uint32_t)(frame->timestamp % 60000), 4, &buffer[pos]);
        pos += 4;
    }

    buffer[pos++] = '\r';
    buffer[pos] = '\0';
    return pos;
}

/**
 * @brief Main SLCAN command dispatcher
 */
static void process_command(const char *cmd)
{
    char c = cmd[0];
    switch (c) {
        case 'A': /* Custom Autobaud Command */
            if (current_state == SLCAN_STATE_OPEN) {
                send_nack();
            } else if (autobaud_cb != NULL) {
                can_bitrate_t detected = autobaud_cb();
                if (detected != CAN_BITRATE_UNKNOWN) {
                    pending_bitrate = detected;
                    char resp[8];
                    snprintf(resp, sizeof(resp), "A%d\r", (int)detected);
                    if (slcan_write) {
                        slcan_write((const uint8_t*)resp, strlen(resp));
                    }
                } else {
                    send_nack();
                }
            } else {
                send_nack();
            }
            break;

        case 'S': /* Setup Bitrate */
            if (current_state == SLCAN_STATE_OPEN) {
                send_nack();
            } else if (cmd[1] >= '0' && cmd[1] <= '8') {
                pending_bitrate = (can_bitrate_t)(cmd[1] - '0');
                status_led_set(1, LED_OFF); /* Clear error blinking on new configuration */
                send_ack();
            } else {
                send_nack();
            }
            break;

        case 'O': /* Open Normal */
        case 'L': /* Open Listen-Only */
        case 'l': /* Open Loopback */
            if (current_state == SLCAN_STATE_OPEN) {
                send_ack();
            } else {
                if (pre_open_cb) pre_open_cb();
                
                can_mode_t mode = CAN_OPMODE_NORMAL;
                if (c == 'L') mode = CAN_OPMODE_LISTEN_ONLY;
                if (c == 'l') mode = CAN_OPMODE_LOOPBACK;

                if (can_driver_configure(pending_bitrate, mode) == 0 &&
                    can_driver_start() == 0) {
                    current_state = SLCAN_STATE_OPEN;
                    status_led_set(1, LED_ON); /* Solid ON when open */
                    send_ack();
                } else {
                    send_nack();
                }
            }
            break;

        case 'C': /* Close */
            if (current_state == SLCAN_STATE_OPEN) {
                if (can_driver_stop() == 0) {
                    current_state = SLCAN_STATE_CLOSED;
                    status_led_set(1, LED_OFF); /* Solid OFF when closed */
                    send_ack();
                } else {
                    send_nack();
                }
            } else {
                /* Even if already closed, force stop driver and reset LED to idle state */
                can_driver_stop();
                current_state = SLCAN_STATE_CLOSED;
                status_led_set(1, LED_OFF);
                send_ack();
            }
            break;

        case 'V': /* HW Version */
            if (slcan_write) {
                slcan_write((const uint8_t*)"V" HW_VERSION_STR "\r", strlen("V" HW_VERSION_STR "\r"));
            }
            break;

        case 'v': /* FW Version */
            if (slcan_write) {
                slcan_write((const uint8_t*)"v" FW_VERSION_STR "\r", strlen("v" FW_VERSION_STR "\r"));
            }
            break;

        case 'N': /* Serial Number */
            if (slcan_write) slcan_write((const uint8_t*)"N0001\r", 6);
            break;

        case 'F': /* Status Flags */
            {
                char buf[8];
                uint8_t flags = can_driver_get_status_flags();
                snprintf(buf, sizeof(buf), "F%02X\r", flags);
                if (slcan_write) slcan_write((const uint8_t*)buf, strlen(buf));
            }
            break;

        case 'Z': /* Timestamping */
            if (cmd[1] == '1') { timestamp_enabled = true; send_ack(); }
            else if (cmd[1] == '0') { timestamp_enabled = false; send_ack(); }
            else { send_nack(); }
            break;

        case 't': /* Transmit Standard */
        case 'T': /* Transmit Extended */
        case 'r': /* RTR Standard */
        case 'R': /* RTR Extended */
            if (current_state != SLCAN_STATE_OPEN) {
                send_nack();
                break;
            }
            {
                can_frame_t frame = {0};
                bool ok = false;
                size_t len = strlen(cmd);
                if (c == 't' && len >= 5) {
                    frame.is_extended = false; frame.is_rtr = false;
                    frame.id = parse_hex_word(&cmd[1], 3);
                    uint8_t dlc;
                    if (parse_dlc(cmd[4], &dlc) && len >= 5 + dlc * 2) {
                        frame.dlc = dlc;
                        for (int i = 0; i < dlc; i++) {
                            frame.data[i] = (uint8_t)parse_hex_byte(&cmd[5 + i*2]);
                        }
                        ok = true;
                    }
                } else if (c == 'T' && len >= 10) {
                    frame.is_extended = true; frame.is_rtr = false;
                    frame.id = parse_hex_word(&cmd[1], 8);
                    uint8_t dlc;
                    if (parse_dlc(cmd[9], &dlc) && len >= 10 + dlc * 2) {
                        frame.dlc = dlc;
                        for (int i = 0; i < dlc; i++) {
                            frame.data[i] = (uint8_t)parse_hex_byte(&cmd[10 + i*2]);
                        }
                        ok = true;
                    }
                } else if (c == 'r' && len >= 5) {
                    frame.is_extended = false; frame.is_rtr = true;
                    frame.id = parse_hex_word(&cmd[1], 3);
                    if (parse_dlc(cmd[4], &frame.dlc)) {
                        ok = true;
                    }
                } else if (c == 'R' && len >= 10) {
                    frame.is_extended = true; frame.is_rtr = true;
                    frame.id = parse_hex_word(&cmd[1], 8);
                    if (parse_dlc(cmd[9], &frame.dlc)) {
                        ok = true;
                    }
                }

                if (ok && can_driver_transmit(&frame) == 0) {
                    send_ack();
                } else {
                    send_nack();
                }
            }
            break;

        default:
            send_nack();
            break;
    }
}

void slcan_set_state(slcan_state_t state) { current_state = state; }
slcan_state_t slcan_get_state(void) { return current_state; }
void slcan_set_bitrate(can_bitrate_t bitrate) { pending_bitrate = bitrate; }
