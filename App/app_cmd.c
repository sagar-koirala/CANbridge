/**
 * @file app_cmd.c
 * @brief Streamlined single-command configuration parser for CANbridge.
 * @author sagar-koirala
 */

#include "app_cmd.h"
#include "can_bridge.h"
#include "usb_serial.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* Private parser state variables */
static bool buffering_app_cmd = false;
static char app_cmd_buf[128];
static uint8_t app_cmd_idx = 0;

static void send_ok(void)
{
    usb_serial_write((const uint8_t *)"$OK\r\n", 5);
}

static void send_error(const char *msg)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "$ERROR,%s\r\n", msg);
    usb_serial_write((const uint8_t *)buf, strlen(buf));
}

static void process_app_command(char *cmd)
{
    /* Fetch reference to global configurations */
    nvs_config_t *cfg = can_bridge_get_mutable_config();
    if (cfg == NULL) {
        send_error("SYSTEM_INIT");
        return;
    }

    /* Standard string separation by spaces to tokenize bash-style CLI arguments */
    char *tokens[10];
    int token_count = 0;
    
    char *token = strtok(cmd, " ");
    while (token != NULL && token_count < 10) {
        tokens[token_count++] = token;
        token = strtok(NULL, " ");
    }

    if (token_count == 0) {
        send_error("EMPTY_CMD");
        return;
    }

    char *base_cmd = tokens[0];

    /* 
     * 1. $CONFIG — The Sole Configuration and Control Namespace
     * Manages all persistent setting modifications (APN, IP, Ports, Auto-Connect, CAN Scan, CAN Baud)
     * as well as Flash save, factory reset, and configuration printing.
     */
    if (strcmp(base_cmd, "$CONFIG") == 0) {
        bool save_req = false;
        bool reset_req = false;
        bool has_arg = false;

        for (int i = 1; i < token_count; i++) {
            char *arg = tokens[i];
            has_arg = true;

            if (strncmp(arg, "--apn=", 6) == 0) {
                const char *val = arg + 6;
                if (strlen(val) > 0 && strlen(val) < sizeof(cfg->apn)) {
                    strncpy(cfg->apn, val, sizeof(cfg->apn) - 1);
                    cfg->apn[sizeof(cfg->apn) - 1] = '\0';
                } else {
                    send_error("INVALID_APN");
                    return;
                }
            }
            else if (strncmp(arg, "--ip=", 5) == 0) {
                const char *val = arg + 5;
                if (strlen(val) > 0 && strlen(val) < sizeof(cfg->remote_ip)) {
                    strncpy(cfg->remote_ip, val, sizeof(cfg->remote_ip) - 1);
                    cfg->remote_ip[sizeof(cfg->remote_ip) - 1] = '\0';
                } else {
                    send_error("INVALID_IP");
                    return;
                }
            }
            else if (strncmp(arg, "--rport=", 8) == 0) {
                int port = atoi(arg + 8);
                if (port > 0 && port <= 65535) {
                    cfg->remote_port = (uint16_t)port;
                } else {
                    send_error("INVALID_RPORT");
                    return;
                }
            }
            else if (strncmp(arg, "--lport=", 8) == 0) {
                int port = atoi(arg + 8);
                if (port > 0 && port <= 65535) {
                    cfg->local_port = (uint16_t)port;
                } else {
                    send_error("INVALID_LPORT");
                    return;
                }
            }
            else if (strncmp(arg, "--auto=", 7) == 0) {
                int val = atoi(arg + 7);
                if (val == 0 || val == 1) {
                    cfg->modem_auto_connect = (uint8_t)val;
                } else {
                    send_error("INVALID_AUTO");
                    return;
                }
            }
            else if (strncmp(arg, "--canscan=", 10) == 0) {
                int val = atoi(arg + 10);
                if (val == 0 || val == 1) {
                    cfg->can_scan_enabled = (uint8_t)val;
                } else {
                    send_error("INVALID_CANSCAN");
                    return;
                }
            }
            else if (strncmp(arg, "--canbaud=", 10) == 0) {
                int speed = atoi(arg + 10);
                if (speed >= 0 && speed <= 8) {
                    cfg->can_bitrate = (uint8_t)speed;
                } else {
                    send_error("INVALID_CANBAUD");
                    return;
                }
            }
            else if (strcmp(arg, "--save") == 0) {
                save_req = true;
            }
            else if (strcmp(arg, "--reset") == 0) {
                reset_req = true;
            }
            else {
                send_error("UNKNOWN_ARG");
                return;
            }
        }

        /* If no arguments were entered, display the active configuration */
        if (!has_arg) {
            char resp[256];
            snprintf(resp, sizeof(resp),
                     "$CONFIG: apn=\"%s\" ip=\"%s\" rport=%d lport=%d auto=%d canscan=%d canbaud=%d\r\n",
                     cfg->apn, cfg->remote_ip, cfg->remote_port, cfg->local_port,
                     cfg->modem_auto_connect, cfg->can_scan_enabled, cfg->can_bitrate);
            usb_serial_write((const uint8_t *)resp, strlen(resp));
            return;
        }

        if (reset_req) {
            nvs_get_defaults(cfg);
        }
        if (save_req) {
            if (!nvs_save_config(cfg)) {
                send_error("SAVE_FAILED");
                return;
            }
        }
        
        send_ok();
    }
    else {
        send_error("UNKNOWN_CMD");
    }
}

bool app_cmd_process_byte(uint8_t c)
{
    if (c == '$') {
        /* Start of a new application command */
        buffering_app_cmd = true;
        app_cmd_idx = 0;
        app_cmd_buf[app_cmd_idx++] = (char)c;
        return true;
    }
    
    if (buffering_app_cmd) {
        if (c == '\r' || c == '\n') {
            app_cmd_buf[app_cmd_idx] = '\0';
            buffering_app_cmd = false;
            
            /* Process the complete command string if it contains actual characters */
            if (app_cmd_idx > 1) {
                process_app_command(app_cmd_buf);
            }
            return true;
        } else {
            if (app_cmd_idx < sizeof(app_cmd_buf) - 1) {
                app_cmd_buf[app_cmd_idx++] = (char)c;
            } else {
                /* Buffer overflow: reset state and notify host */
                buffering_app_cmd = false;
                send_error("OVERFLOW");
            }
            return true;
        }
    }
    
    /* Character does not belong to a '$' command, forward to SLCAN */
    return false;
}
