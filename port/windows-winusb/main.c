/*
 * Copyright (C) 2014 BlueKitchen GmbH
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holders nor the names of
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 * 4. Any redistribution, use, or modification is done solely for
 *    personal benefit and not for any commercial purpose or for
 *    monetary gain.
 *
 * THIS SOFTWARE IS PROVIDED BY BLUEKITCHEN GMBH AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL BLUEKITCHEN
 * GMBH OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
 * THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 * Please inquire about commercial licensing options at 
 * contact@bluekitchen-gmbh.com
 *
 */

#define BTSTACK_FILE__ "main.c"

// *****************************************************************************
//
// minimal setup for HCI code
//
// *****************************************************************************
#include <Windows.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>

#include "btstack_config.h"

#include "ble/le_device_db_tlv.h"
#include "btstack_audio.h"
#include "btstack_debug.h"
#include "btstack_event.h"
#include "btstack_memory.h"
#include "btstack_run_loop.h"
#include "btstack_run_loop_windows.h"
#include "btstack_stdin.h"
#include "btstack_stdin_windows.h"
#include "btstack_tlv_windows.h"
#include "btstack_chipset_realtek.h"
#include "classic/btstack_link_key_db_tlv.h"
#include "hal_led.h"
#include "hci.h"
#include "hci_dump.h"
#include "hci_dump_windows_fs.h"
#include "hci_transport.h"
#include "hci_transport_usb.h"

int btstack_main(int argc, const char * argv[]);

static btstack_packet_callback_registration_t hci_event_callback_registration;

#define TLV_DB_PATH_PREFIX "btstack_"
#define TLV_DB_PATH_POSTFIX ".tlv"
static char tlv_db_path[MAX_PATH];
static const btstack_tlv_t * tlv_impl;
static btstack_tlv_windows_t   tlv_context;
static bd_addr_t             local_addr;
static bool shutdown_triggered;
// Set when the stack was started through start_gamepad() rather than main().
// A host application must never be terminated by exit() from inside the DLL.
static bool running_as_dll;
static bool gamepad_running;

/**
 * Build a path for a file BTstack needs to write.
 *
 * When this code is loaded as a DLL, the working directory belongs to the host
 * application and may not be writable - NX Macro Controller, for example, lives under
 * "C:\Program Files (x86)". Writing the pairing database there fails with
 * ERROR_ACCESS_DENIED, so no bonding is ever stored and the console can never see a
 * reconnect advertisement. Keep such files in the per-user application data folder and
 * only fall back to the working directory when that is unavailable.
 */
static void resolve_writable_path(const char * filename, char * out, uint16_t out_len){
    const char * local_app_data = getenv("LOCALAPPDATA");

    if (local_app_data != NULL){
        btstack_strcpy(out, out_len, local_app_data);
        btstack_strcat(out, out_len, "\\btstack");
        if (CreateDirectoryA(out, NULL) || (GetLastError() == ERROR_ALREADY_EXISTS)){
            btstack_strcat(out, out_len, "\\");
            btstack_strcat(out, out_len, filename);
            return;
        }
    }
    btstack_strcpy(out, out_len, filename);
}

#define USB_VENDOR_ID_REALTEK 0x0bda

// Realtek Controllers are also sold under OEM Vendor IDs. Match the VID/PID pair from
// the Realtek patch table so that an OEM device uses the corresponding firmware entry.
static bool is_realtek_controller(uint16_t vendor_id, uint16_t product_id){
    if (vendor_id == USB_VENDOR_ID_REALTEK) return true;
    uint16_t i;
    uint16_t num_controllers = btstack_chipset_realtek_get_num_usb_controllers();
    for (i = 0; i < num_controllers; i++){
        uint16_t known_vendor_id;
        uint16_t known_product_id;
        btstack_chipset_realtek_get_vendor_product_id(i, &known_vendor_id, &known_product_id);
        if ((known_vendor_id == vendor_id) && (known_product_id == product_id)) return true;
    }
    return false;
}

static void packet_handler (uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size){
    if (packet_type != HCI_EVENT_PACKET) return;

    if (hci_event_packet_get_type(packet) == HCI_EVENT_TRANSPORT_USB_INFO){
        uint16_t vendor_id  = hci_event_transport_usb_info_get_vendor_id(packet);
        uint16_t product_id = hci_event_transport_usb_info_get_product_id(packet);
        printf("USB device 0x%04x/0x%04x\n", vendor_id, product_id);
        if (is_realtek_controller(vendor_id, product_id)){
            printf("Realtek Controller - requires firmware and config download\n");
            btstack_chipset_realtek_set_product_id(product_id);
            hci_set_chipset(btstack_chipset_realtek_instance());
            hci_enable_custom_pre_init();
        }
        return;
    }

    if (hci_event_packet_get_type(packet) != BTSTACK_EVENT_STATE) return;
    switch (btstack_event_state_get_state(packet)){
        case HCI_STATE_WORKING:
            gap_local_bd_addr(local_addr);
            printf("BTstack up and running on %s.\n", bd_addr_to_str(local_addr));
            {
                char tlv_filename[64];
                btstack_strcpy(tlv_filename, sizeof(tlv_filename), TLV_DB_PATH_PREFIX);
                btstack_strcat(tlv_filename, sizeof(tlv_filename), bd_addr_to_str_with_delimiter(local_addr, '-'));
                btstack_strcat(tlv_filename, sizeof(tlv_filename), TLV_DB_PATH_POSTFIX);
                resolve_writable_path(tlv_filename, tlv_db_path, sizeof(tlv_db_path));
            }
            printf("Pairing DB: %s\n", tlv_db_path);
            tlv_impl = btstack_tlv_windows_init_instance(&tlv_context, tlv_db_path);
            btstack_tlv_set_instance(tlv_impl, &tlv_context);
#ifdef ENABLE_CLASSIC
            hci_set_link_key_db(btstack_link_key_db_tlv_get_instance(tlv_impl, &tlv_context));
#endif
#ifdef ENABLE_BLE
            le_device_db_tlv_configure(tlv_impl, &tlv_context);
#endif
            break;
        case HCI_STATE_OFF:
            btstack_tlv_windows_deinit(&tlv_context);
            if (!shutdown_triggered) break;
            if (running_as_dll){
                // Loaded by a host application: exit() would terminate the host as well.
                // Leave the run loop so start_gamepad() returns to its caller instead.
                btstack_run_loop_trigger_exit();
                break;
            }
            // reset stdin
            btstack_stdin_reset();
            log_info("Good bye, see you.\n");
            exit(0);
            break;
        default:
            break;
    }
}

static void trigger_shutdown(void){
    printf("CTRL-C - SIGINT received, shutting down..\n");
    log_info("sigint_handler: shutting down");
    shutdown_triggered = true;
    hci_power_control(HCI_POWER_OFF);
}

static int led_state = 0;
void hal_led_toggle(void){
    led_state = 1 - led_state;
    printf("LED State %u\n", led_state);
}

#define USB_MAX_PATH_LEN 7
int main(int argc, const char * argv[]){

    // Prevent stdout buffering
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("BTstack/windows-winusb booting up\n");

    /// GET STARTED with BTstack ///
    btstack_memory_init();
    btstack_run_loop_init(btstack_run_loop_windows_get_instance());

    // log into file using HCI_DUMP_PACKETLOGGER format
    // HCI log is opt-in so release builds stay quiet: set BTSTACK_HCI_DUMP=1 to capture
    // hci_dump.pklg next to the executable when a connection problem needs diagnosing.
    const char * hci_dump_env = getenv("BTSTACK_HCI_DUMP");
    if ((hci_dump_env != NULL) && (hci_dump_env[0] != '0')){
        static char pklg_path[MAX_PATH];
        resolve_writable_path("hci_dump.pklg", pklg_path, sizeof(pklg_path));
        hci_dump_windows_fs_open(pklg_path, HCI_DUMP_PACKETLOGGER);
        hci_dump_init(hci_dump_windows_fs_get_instance());
        printf("Packet Log: %s\n", pklg_path);
    }

    // init HCI
    hci_init(hci_transport_usb_instance(), NULL);

#ifdef HAVE_PORTAUDIO
    btstack_audio_sink_set_instance(btstack_audio_portaudio_sink_get_instance());
    btstack_audio_source_set_instance(btstack_audio_portaudio_source_get_instance());
#endif

    // inform about BTstack state
    hci_event_callback_registration.callback = &packet_handler;
    hci_add_event_handler(&hci_event_callback_registration);

    // setup stdin to handle CTRL-c
    btstack_stdin_windows_init();
    btstack_stdin_window_register_ctrl_c_callback(&trigger_shutdown);

    // register known Realtek USB Controllers
    uint16_t realtek_num_controllers = btstack_chipset_realtek_get_num_usb_controllers();
    uint16_t i;
    for (i = 0; i < realtek_num_controllers; i++){
        uint16_t vendor_id;
        uint16_t product_id;
        btstack_chipset_realtek_get_vendor_product_id(i, &vendor_id, &product_id);
        hci_transport_usb_add_device(vendor_id, product_id);
    }

    // setup app
    btstack_main(argc, argv);

    // go
    btstack_run_loop_execute();

    return 0;
}

//
// btkeyLib entry points: run/stop the BTstack run loop from a host application
// that loaded btkeyLib.dll
//
__declspec(dllexport) void start_gamepad(void);
__declspec(dllexport) void shutdown_gamepad(void);

void start_gamepad(void){
    static const char * args[] = { "btkeyLib", NULL };

    // NX Macro Controller's connect button is not a toggle, so a second press calls this
    // again. Re-entering main() would re-initialise BTstack underneath the running stack
    // and take the host application down with it.
    if (gamepad_running) return;
    gamepad_running = true;
    running_as_dll = true;
    shutdown_triggered = false;

    main(1, args);

    gamepad_running = false;
}

void shutdown_gamepad(void){
    if (!gamepad_running) return;
    trigger_shutdown();
}
