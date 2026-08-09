# Makefile for windows WinUSB based examples
BTSTACK_ROOT ?= ../..

CORE += main.c btstack_stdin_windows.c btstack_tlv_windows.c hci_dump_windows_fs.c

COMMON  += hci_transport_h2_winusb.c btstack_run_loop_windows.c le_device_db_tlv.c btstack_link_key_db_tlv.c wav_util.c
COMMON  += rijndael.c btstack_chipset_realtek.c

include ${BTSTACK_ROOT}/example/Makefile.inc

# CC = gcc-fsf-4.9
CFLAGS  += -g -Wall -Wmissing-prototypes -Wstrict-prototypes -Wshadow

CFLAGS += -I${BTSTACK_ROOT}/platform/windows \
		  -I${BTSTACK_ROOT}/platform/posix \
		  -I${BTSTACK_ROOT}/platform/embedded \
          -I${BTSTACK_ROOT}/3rd-party/rijndael \
          -I${BTSTACK_ROOT}/3rd-party/tinydir \
          -I${BTSTACK_ROOT}/chipset/realtek

VPATH += ${BTSTACK_ROOT}/3rd-party/rijndael

VPATH += ${BTSTACK_ROOT}/platform/embedded
VPATH += ${BTSTACK_ROOT}/platform/posix
VPATH += ${BTSTACK_ROOT}/platform/windows
VPATH += ${BTSTACK_ROOT}/chipset/csr
VPATH += ${BTSTACK_ROOT}/chipset/realtek

# use pkg-config for portaudio
# CFLAGS  += $(shell pkg-config portaudio-2.0 --cflags) -DHAVE_PORTAUDIO
# LDFLAGS += $(shell pkg-config portaudio-2.0 --libs)
# hard coded flags for portaudio in /usr/local/lib
# CFLAGS  += -I/usr/local/include -DHAVE_PORTAUDIO
# LDFLAGS += -L/sw/lib -lportaudio -Wl,-framework,CoreAudio -Wl,-framework,AudioToolbox -Wl,-framework,AudioUnit -Wl,-framework,Carbon

LDFLAGS += -lsetupapi -lwinusb

EXAMPLES = ${EXAMPLES_GENERAL} ${EXAMPLES_CLASSIC_ONLY} ${EXAMPLES_LE_ONLY} ${EXAMPLES_DUAL_MODE}
EXAMPLES += csr_set_bd_addr
EXAMPLES += pan_lwip_http_server

csr_set_bd_addr: ${CORE_OBJ} ${COMMON_OBJ} btstack_chipset_csr.o csr_set_bd_addr.o
	${CC} $^ ${CFLAGS} ${LDFLAGS} -o $@

btkeyLib.dll: ${CORE_OBJ} ${COMMON_OBJ} ${CLASSIC_OBJ} ${SDP_CLIENT} btstack_ring_buffer.o hid_device.o btstack_hid_parser.o btkeyLib.o
	${CC} $^ ${CFLAGS} ${LDFLAGS} -g -o $@ -shared

# standalone build of the same code, for capturing HCI logs without a host application
btkeyLib.exe: ${CORE_OBJ} ${COMMON_OBJ} ${CLASSIC_OBJ} ${SDP_CLIENT} btstack_ring_buffer.o hid_device.o btstack_hid_parser.o btkeyLib.o
	${CC} $^ ${CFLAGS} ${LDFLAGS} -g -o $@

# Switch 2 Pro Controller emulation (LE peripheral)
SWITCH2_OBJ = ${CORE_OBJ} ${COMMON_OBJ} ${ATT_OBJ} ${GATT_SERVER_OBJ} att_db_util.o switch2Lib.o switch2_motion.o switch2_nfc.o

switch2Lib.dll: ${SWITCH2_OBJ}
	${CC} $^ ${CFLAGS} ${LDFLAGS} -g -o $@ -shared

# standalone build of the same code. Set SWITCH2LIB_DEBUG=1 for verbose output and an HCI log
switch2Lib.exe: ${SWITCH2_OBJ}
	${CC} $^ ${CFLAGS} ${LDFLAGS} -g -o $@

all: ${EXAMPLES}
