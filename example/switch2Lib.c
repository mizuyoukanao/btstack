//==============================================================================================
/**
 * @file    switch2Lib.c
 * @brief   Switch 2 Pro Controller エミュレータ (Bluetooth LE ペリフェラル)
 *
 * Switch 2 のコントローラは Switch 1 と違い Bluetooth LE を使い、標準の HID over GATT
 * ではなく独自の GATT サービスと独自のペアリング手順を実装している。本ファイルは
 * 実機 Pro Controller 2 と同じアドバタイズデータ・GATT 構成・コマンド応答を持つ
 * LE ペリフェラルとして振る舞い、Switch 2 本体からコントローラーとして認識させる。
 *
 * 公開 API は btkeyLib (Switch 1 用) と同じシグネチャで、DLL を差し替えるだけで
 * ホストアプリケーションが Switch 2 を操作できるようにしてある。詳細は switch2Lib.h。
 *
 * 大まかな流れ:
 *   1. 実機と同じアドバタイズを出す              → 本体の「コントローラー」画面に出る
 *   2. 本体が接続し、コマンド 0x15 でペアリング   → LTK = A1 ^ B1 を導出して保存
 *   3. 本体が切断し、LTK で暗号化して再接続       → sm_register_ltk_callback() で差し替え
 *   4. 本体が初期化コマンドを流し、0x0c/04 で完了 → 登録成立
 *   5. handle 0x000e を購読 → 入力レポート送信開始
 *
 * プロトコル情報の出典:
 *   https://github.com/ndeadly/switch2_controller_research
 */
//==============================================================================================
#define BTSTACK_FILE__ "switch2Lib.c"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#ifdef _WIN32
#include <windows.h>
#endif

#include "btstack.h"

#include "switch2Lib.h"
#include "switch2_motion.h"
#include "switch2_nfc.h"

// btstack_config.h の ENABLE_PRINTF_TO_LOG により printf がパケットログへ流し込まれるが、
// 本ファイルは日本語を出力するため tool/dump_pklg.py が ASCII デコードで落ちる。
// コンソールへ直接出力し、pklg には HCI パケットだけを残す
#undef printf

//----------------------------------------------------------
// ログ出力。DLL の既定は無効
//----------------------------------------------------------
static bool log_enabled;

#define LOG(...) do { if (log_enabled) printf(__VA_ARGS__); } while (0)

static void log_hex(const char * label, const uint8_t * data, uint16_t len){
    uint16_t i;
    if (!log_enabled) return;
    printf("%s (%u byte):", label, len);
    for (i = 0; i < len; i++){
        printf(" %02x", data[i]);
    }
    printf("\n");
}

//----------------------------------------------------------
// 実機 Pro Controller 2 のアドバタイズデータ
//
//   02 01 06                    Flags: LE General Discoverable, BR/EDR not supported
//   1b ff 53 05 ...             Manufacturer Specific Data (26 byte)
//
// 製造者データ内のオフセット (資料 bluetooth_interface.md より):
//   0x0  Manufacturer ID  0x0553 (Nintendo)
//   0x5  Vendor ID        0x057E (Nintendo)
//   0x7  Product ID       0x2069 (Pro Controller 2)
//   0xB  種別             0x00 = 通常/再接続, 0x81 = 本体スリープ復帰
//   0xC  アドレス         本体の BD_ADDR (逆順)。発見用は全て 0
//
// 合計 31 byte で LE アドバタイズの上限ちょうど
//----------------------------------------------------------
static uint8_t adv_data[] = {
    0x02, 0x01, 0x06,
    0x1b, 0xff, 0x53, 0x05, 0x01, 0x00, 0x03, 0x7e, 0x05, 0x69, 0x20, 0x00, 0x01,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00
};

// 製造者データは adv_data[5] から始まるので、資料のオフセット + 5
#define ADV_OFFSET_TYPE      16   // 資料 0xB
#define ADV_OFFSET_BD_ADDR   17   // 資料 0xC、6 byte 逆順

#define ADV_TYPE_NORMAL      0x00
#define ADV_TYPE_WAKE        0x81

// 本体復帰アドバタイズを出し続ける時間。本体が応答しなければ通常に戻す
#define WAKE_ADV_DURATION_MS 5000

typedef enum {
    ADV_MODE_DISCOVERY = 0,   // 未ペアリング。アドレス欄は 0 埋め
    ADV_MODE_RECONNECT,       // ペアリング済み。本体アドレスを載せる
    ADV_MODE_WAKE,            // 上記 + 種別 0x81 で本体を起こす
} adv_mode_t;

//----------------------------------------------------------
// GATT の 128bit UUID
//
// att_db_util_add_*_uuid128() は上位バイト先頭 (表記どおりの並び) を期待する
//----------------------------------------------------------
#define UUID128(a,b,c,d,e,f,g,h,i,j,k,l,m,n,o,p) { 0x##a,0x##b,0x##c,0x##d,0x##e,0x##f,0x##g,0x##h,0x##i,0x##j,0x##k,0x##l,0x##m,0x##n,0x##o,0x##p }

// 00c5af5d-1964-4e30-8f51-1956f96bd28x
static const uint8_t uuid_svc_unknown[]   = UUID128(00,c5,af,5d,19,64,4e,30,8f,51,19,56,f9,6b,d2,80);
static const uint8_t uuid_unknown_read1[] = UUID128(00,c5,af,5d,19,64,4e,30,8f,51,19,56,f9,6b,d2,81);
static const uint8_t uuid_unknown_write[] = UUID128(00,c5,af,5d,19,64,4e,30,8f,51,19,56,f9,6b,d2,82);
static const uint8_t uuid_unknown_read2[] = UUID128(00,c5,af,5d,19,64,4e,30,8f,51,19,56,f9,6b,d2,83);

// ab7de9be-89fe-49ad-828f-118f09df7fdx  (メインサービス)
static const uint8_t uuid_svc_main[]      = UUID128(ab,7d,e9,be,89,fe,49,ad,82,8f,11,8f,09,df,7f,d0);
static const uint8_t uuid_input_common[]  = UUID128(ab,7d,e9,be,89,fe,49,ad,82,8f,11,8f,09,df,7f,d2);
static const uint8_t uuid_notify_fde[]    = UUID128(ab,7d,e9,be,89,fe,49,ad,82,8f,11,8f,09,df,7f,de);
static const uint8_t uuid_write_fdf[]     = UUID128(ab,7d,e9,be,89,fe,49,ad,82,8f,11,8f,09,df,7f,df);

// Pro Controller 固有
static const uint8_t uuid_input_procon[]  = UUID128(74,92,86,6c,ec,3e,46,19,82,58,32,75,5f,fc,c0,f8);
static const uint8_t uuid_input_extra[]   = UUID128(74,92,86,6c,ec,3e,46,19,82,58,32,75,5f,fc,c0,f9);
static const uint8_t uuid_rumble[]        = UUID128(cc,48,3f,51,92,58,42,7d,a9,39,63,0c,31,f7,2b,05);
static const uint8_t uuid_rumble2[]       = UUID128(cc,48,3f,51,92,58,42,7d,a9,39,63,0c,31,f7,2b,06);
static const uint8_t uuid_cmd_basic[]     = UUID128(64,9d,4a,c9,8e,b7,4e,6c,af,44,1e,a5,4f,e5,f0,05);
static const uint8_t uuid_cmd_rumble[]    = UUID128(3d,ac,bc,7e,69,55,40,b5,8e,af,6f,98,09,e8,b3,79);
static const uint8_t uuid_cmd_rumble2[]   = UUID128(3d,ac,bc,7e,69,55,40,b5,8e,af,6f,98,09,e8,b3,80);
static const uint8_t uuid_cmd_firmware[]  = UUID128(41,47,42,3d,fd,ae,4d,f7,a4,f7,d2,3e,5d,f5,9f,8d);
static const uint8_t uuid_cmd_resp[]      = UUID128(c7,65,a9,61,d9,d8,4d,36,a2,0a,53,15,b1,11,83,6a);
static const uint8_t uuid_cmd_resp_ext[]  = UUID128(50,6d,9f,7d,42,78,4e,95,a5,49,32,6b,a7,76,57,e0);
static const uint8_t uuid_notify_d3bd[]   = UUID128(d3,bd,69,d2,84,1c,42,41,ab,15,f8,6f,40,6d,2a,80);

// キャラクタリスティック記述子 (用途不明・実機に存在するので合わせておく)
static const uint8_t uuid_desc_input[]    = UUID128(67,9d,55,10,5a,24,4d,ee,95,57,95,df,80,48,6e,cb);
static const uint8_t uuid_desc_resp[]     = UUID128(b7,46,df,8c,f3,58,49,5b,9c,d2,e3,bb,ed,a4,f9,79);

static const char device_name[] = "Pro Controller";

//----------------------------------------------------------
// 実機キャプチャ (btle_procon2_*.pcapng) から得た値
//----------------------------------------------------------

// 本体は接続後すぐ、用途不明サービスの READ キャラクタリスティックを UUID 指定で読む。
// ここが空だと本体は先へ進まない
static const uint8_t value_unknown_read1[] = { 0x04, 0x00, 0x05, 0x00, 0x01, 0x01, 0x00 };
static const uint8_t value_unknown_read2[] = { 0x44, 0x3d, 0xd0, 0x15, 0xf8, 0x9e, 0x93, 0x2e };

// コマンド/応答のフレーミング
#define CMD_PAD_LEN       33    // 本体→コントローラ (handle 0x0016) の先頭パディング
#define RSP_PAD_LEN       14    // コントローラ→本体 (handle 0x001e) の先頭パディング
#define PKT_HEADER_LEN     8
#define PKT_DIR_REQUEST 0x91
#define PKT_DIR_RESPONSE 0x01
#define PKT_TRANSPORT_BT 0x01
#define RSP_HDR_BYTE4   0x10   // 応答ヘッダの固定値
#define RSP_HDR_ACK     0x78

// ペアリングでコントローラが返す固定の公開鍵 B1
static const uint8_t device_public_key[16] = {
    0x5c, 0xf6, 0xee, 0x79, 0x2c, 0xdf, 0x05, 0xe1,
    0xba, 0x2b, 0x63, 0x25, 0xc4, 0x1a, 0x5f, 0x10
};

//----------------------------------------------------------
// 本体が初期化時に読むフラッシュ領域 (memory_layout.md)
//
// 0x013000 はシリアル・VID/PID・カラーを含み、send_padcolor() が書き換える。
// 0x013080 / 0x0130c0 の末尾 9 byte はスティックのキャリブレーションで、
// 起動時に「中立 = 2048」の素直な値へ差し替える (install_stick_calibration)
//----------------------------------------------------------
typedef struct {
    uint32_t address;
    uint16_t len;
    const uint8_t * data;
} flash_region_t;

// 0x13019 本体色 / 0x1301C ボタン色 / 0x1301F ハイライト色 / 0x13022 グリップ色
#define FLASH_COLOR_OFFSET 0x19

static uint8_t flash_013000[] = {
    0x01,0x00,0x48,0x45,0x4a,0x37,0x31,0x30,0x30,0x31,0x31,0x32,0x31,0x32,0x34,0x37,
    0x00,0x00,0x7e,0x05,0x69,0x20,0x01,0x06,0x01,0x23,0x23,0x23,0xa0,0xa0,0xa0,0xe6,
    0xe6,0xe6,0x32,0x32,0x32,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,
    0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,
};
static const uint8_t flash_013040[] = {
    0x3b,0xe0,0xd3,0x41,0xc6,0x60,0x6a,0xbc,0x4d,0xd7,0xa2,0xbb,0x71,0x1e,0xdd,0x37,
};
static const uint8_t flash_013060[] = {
    0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,
    0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,
};

// 0x130A8 (= この配列の offset 0x28) が左スティックのキャリブレーション
#define FLASH_STICK_CALIB_OFFSET 0x28
static uint8_t flash_013080[] = {
    0x01,0xad,0xd9,0x9a,0x55,0x56,0x65,0xa0,0x00,0x0a,0xa0,0x00,0x0a,0xe2,0x20,0x0e,
    0xe2,0x20,0x0e,0x9a,0xad,0xd9,0x9a,0xad,0xd9,0x0a,0xa5,0x50,0x0a,0xa5,0x50,0x2f,
    0xf6,0x62,0x2f,0xf6,0x62,0x0a,0xff,0xff,0xb3,0x67,0x83,0x2e,0x66,0x5e,0x3a,0x06,
    0x5f,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,
};
// 0x130E8 (= この配列の offset 0x28) が右スティックのキャリブレーション
static uint8_t flash_0130c0[] = {
    0x01,0xad,0xd9,0x9a,0x55,0x56,0x65,0xa0,0x00,0x0a,0xa0,0x00,0x0a,0xe2,0x20,0x0e,
    0xe2,0x20,0x0e,0x9a,0xad,0xd9,0x9a,0xad,0xd9,0x0a,0xa5,0x50,0x0a,0xa5,0x50,0x2f,
    0xf6,0x62,0x2f,0xf6,0x62,0x0a,0xff,0xff,0x2c,0x08,0x84,0xd1,0x65,0x63,0x2a,0x26,
    0x62,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,
};
static const uint8_t flash_013100[] = {
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xa6,0xf2,0x62,0xbd,
    0xa8,0x00,0x08,0x3d,0x2f,0xed,0x20,0x41,
};

static const flash_region_t flash_regions[] = {
    { 0x013000, sizeof(flash_013000), flash_013000 },
    { 0x013040, sizeof(flash_013040), flash_013040 },
    { 0x013060, sizeof(flash_013060), flash_013060 },
    { 0x013080, sizeof(flash_013080), flash_013080 },
    { 0x0130c0, sizeof(flash_0130c0), flash_0130c0 },
    { 0x013100, sizeof(flash_013100), flash_013100 },
};

// コマンド 0x11/0x01 の応答 (4 byte)
static const uint8_t response_1101[] = { 0x01, 0x00, 0x00, 0x00 };

// コマンド 0x11/0x03 の応答。実機キャプチャから採取
static const uint8_t response_1103[] = {
    0x01, 0x20, 0x03, 0x00, 0x00, 0x0a, 0xe8, 0x1c, 0x3b, 0x79, 0x7d, 0x8b, 0x3a, 0x0a,
    0xe8, 0x9c, 0x42, 0x58, 0xa0, 0x0b, 0x42, 0x0a, 0xe8, 0x9c, 0x41, 0x58, 0xa0, 0x0b, 0x41,
};

//----------------------------------------------------------
// 入力レポート 0x09 (Pro Controller 2、63 byte)
//
//   [0]      カウンタ
//   [1]      電源情報  [0]=外部電源 [1]=充電中 [2:5]=残量(0-9)
//   [2..4]   ボタン
//   [5..7]   左スティック (12bit パック)
//   [8..10]  右スティック
//   [11]     0x38 (機能ビット 5 有効時) / 0x30
//   [12]     NFC 状態
//   [13]     ヘッドセット状態
//   [14]     モーションデータ長 (0 / 30 / 40)
//   [15..54] モーションデータ
//   [55..62] 予約
//----------------------------------------------------------
#define INPUT_REPORT_SIZE       63
#define INPUT_REPORT_HANDLE     0x000e
#define INPUT_REPORT_CCCD       0x000f
// 本体が張ってくる接続間隔に合わせる。実機は 5ms (BLE 仕様下限 7.5ms 未満) を使うが、
// ドングルや状況によっては 15ms になるため、接続時に実際の値へ追従させる
#define INPUT_REPORT_INTERVAL_DEFAULT_MS 15

#define POWER_INFO_DEFAULT      0x1c   // 外部電源なし、残量 7

// 本体が機能有効化 (0x0c/04) で立てるモーション有効ビット
#define FEATURE_BIT_MOTION      0x04

// 出力レポート 0x02 (振動) が届くハンドル
#define RUMBLE_HANDLE           0x0012
// 最後に振動データを受け取ってから get_rumble() が false に戻るまでの時間。
// Switch 2 は振動の変化時にしか出力レポートを送ってこないため必要
#define RUMBLE_HOLD_MS          300

//----------------------------------------------------------
// 状態
//----------------------------------------------------------
static btstack_packet_callback_registration_t hci_event_callback_registration;
static btstack_packet_callback_registration_t sm_event_callback_registration;

static hci_con_handle_t con_handle = HCI_CON_HANDLE_INVALID;
static uint8_t   appearance_value[] = { 0x00, 0x00 };
static bd_addr_t null_addr;

static uint8_t  response_buffer[256];
static uint16_t response_len;
static bool     response_pending;

static uint8_t  pairing_ltk[16];        // A1 ^ B1 (無線上のバイト順)
static bool     pairing_ltk_valid;
static bd_addr_t peer_address;          // 接続してきた本体のアドレス
static uint8_t   peer_address_type;

// 本体側の登録が完了したか。0x15/03 の時点ではまだ完了しておらず、
// その後の初期化 (機能有効化 0x0c/04) まで通って成立する。
// 早く再接続用アドバタイズに切り替えると、登録未完のまま本体から見つけられなくなる
static bool registration_complete;
// 本体が 0x0c/04 で有効化した機能ビット。入力レポート [11] に反映する
static uint8_t feature_flags;

static btstack_crypto_aes128_t aes_request;
static uint8_t  aes_key[16];
static uint8_t  aes_plaintext[16];
static uint8_t  aes_ciphertext[16];

// ボンド済みの本体アドレス。別スレッドから参照するため run loop 側で複製しておく
static bd_addr_t bonded_console_addr;
static bool      bonded_console_valid;

// 本体復帰アドバタイズ
static btstack_context_callback_registration_t wake_callback_registration;
static btstack_timer_source_t wake_timer;
static bool wake_request_pending;
static bool wake_advertising;

//----------------------------------------------------------
// コントローラ状態 (公開 API が書き換える)
//----------------------------------------------------------
static uint32_t button_flg;
static uint16_t stick_l_x = SWITCH2_STICK_CENTER;
static uint16_t stick_l_y = SWITCH2_STICK_CENTER;
static uint16_t stick_r_x = SWITCH2_STICK_CENTER;
static uint16_t stick_r_y = SWITCH2_STICK_CENTER;
// 既定は「机に置いた状態」= Z 軸に 1g。ホストが send_accel() を呼ばない場合でも
// 自由落下扱いにならないようにする (4096 count = 1g)
static int16_t  accel_x_flg = 0;
static int16_t  accel_y_flg = 0;
static int16_t  accel_z_flg = 4096;
static int16_t  gyro1_flg, gyro2_flg, gyro3_flg;

static uint32_t rumble_bflag;
static uint32_t rumble_last_ms;
static bool     rumble_seen;

static switch2_motion_t motion_state;

//----------------------------------------------------------
// NFC (amiibo) の状態
//
// 実機の状態値: 0x09 = タグ選択済み / 0x04 = 読み書き中 /
//               0x05 = 書き込み確定 / 0x07 + 詳細 0x41 = タグなし
//
// 入力レポート [12] は「タグの有無」ではなく 3bit のイベント状態で、
// NFC プロセッサが次の段へ進むたびに 0-7 を巡回する。本体はこの遷移を
// 待ってから 0x05 を投げてくるため、固定値にすると 2 回目の読み取りで止まる
//----------------------------------------------------------
#define NFC_STATUS_NO_TAG        0x07
#define NFC_DETAIL_NO_TAG        0x41
#define NFC_STATUS_SELECTED      0x09
#define NFC_STATUS_OPERATION     0x04
#define NFC_STATUS_WRITE_DONE    0x05
// 実機は 0x03 (スキャン開始) の約 40ms 後にレポートの NFC 状態を進める
#define NFC_HID_EVENT_DELAY_MS   40

static switch2_nfc_tag_t nfc_tag;
static uint8_t  nfc_status = NFC_STATUS_NO_TAG;
static uint8_t  nfc_detail = NFC_DETAIL_NO_TAG;
static uint8_t  nfc_hid_state;
static bool     nfc_hid_event_pending;
static uint32_t nfc_hid_event_due_ms;
static bool     nfc_scan_active;
static bool     nfc_write_mode;
static uint8_t  nfc_operation_metadata[SWITCH2_NFC_OPERATION_META_SIZE];
static uint8_t  nfc_read_buffer[SWITCH2_NFC_READ_PAYLOAD_SIZE];
static bool     nfc_read_buffer_valid;
static uint8_t  nfc_write_staging[SWITCH2_NFC_WRITE_STAGING_SIZE];
static uint8_t  nfc_write_coverage[SWITCH2_NFC_WRITE_STAGING_SIZE];

//----------------------------------------------------------
// 12bit パックのスティック値
//----------------------------------------------------------
static void pack_stick(uint8_t * dst, uint16_t x, uint16_t y){
    dst[0] = x & 0xff;
    dst[1] = ((x >> 8) & 0x0f) | ((y & 0x0f) << 4);
    dst[2] = (y >> 4) & 0xff;
}

/**
 * スティックのキャリブレーションを「中立 2048」の素直な値へ差し替える。
 *
 * 実機の値は個体ごとの生 ADC 値 (左 1971/2102 など) で、そのままだと
 * send_stick_l(2048, 2048) が中立にならない。btkeyLib と同じ感覚で使えるよう、
 * 中心 0x800・可動幅 ±0x600 に置き換える。並びは [中心][最小差分][最大差分]。
 */
static void install_stick_calibration(void){
    uint8_t calib[9];
    pack_stick(&calib[0], 0x800, 0x800);
    pack_stick(&calib[3], 0x600, 0x600);
    pack_stick(&calib[6], 0x600, 0x600);
    memcpy(&flash_013080[FLASH_STICK_CALIB_OFFSET], calib, sizeof(calib));
    memcpy(&flash_0130c0[FLASH_STICK_CALIB_OFFSET], calib, sizeof(calib));
}

//----------------------------------------------------------
// ボタンの読み替え
//
// btkeyLib (Switch 1) のビット割り当てを Switch 2 の入力レポート 0x09 の
// 3 byte ビットフィールドへ変換する。両者は配置が全く違う
//----------------------------------------------------------
typedef struct {
    uint32_t src;     // SWITCH2_BTN_*
    uint8_t  index;   // 入力レポート [2..4] のどれか
    uint8_t  mask;
} button_map_t;

static const button_map_t button_map[] = {
    // レポート [2]: 0x80 R スティック / 0x40 + / 0x20 ZR / 0x10 R / 0x08 X / 0x04 Y / 0x02 A / 0x01 B
    { SWITCH2_BTN_B,        0, 0x01 },
    { SWITCH2_BTN_A,        0, 0x02 },
    { SWITCH2_BTN_Y,        0, 0x04 },
    { SWITCH2_BTN_X,        0, 0x08 },
    { SWITCH2_BTN_R,        0, 0x10 },
    { SWITCH2_BTN_ZR,       0, 0x20 },
    { SWITCH2_BTN_PLUS,     0, 0x40 },
    { SWITCH2_BTN_STICK_R,  0, 0x80 },
    // レポート [3]: 0x80 L スティック / 0x40 - / 0x20 ZL / 0x10 L / 0x08 上 / 0x04 左 / 0x02 右 / 0x01 下
    { SWITCH2_BTN_DOWN,     1, 0x01 },
    { SWITCH2_BTN_RIGHT,    1, 0x02 },
    { SWITCH2_BTN_LEFT,     1, 0x04 },
    { SWITCH2_BTN_UP,       1, 0x08 },
    { SWITCH2_BTN_L,        1, 0x10 },
    { SWITCH2_BTN_ZL,       1, 0x20 },
    { SWITCH2_BTN_MINUS,    1, 0x40 },
    { SWITCH2_BTN_STICK_L,  1, 0x80 },
    // レポート [4]: 0x10 C / 0x08 GL / 0x04 GR / 0x02 キャプチャ / 0x01 HOME
    { SWITCH2_BTN_HOME,     2, 0x01 },
    { SWITCH2_BTN_CAPTURE,  2, 0x02 },
    { SWITCH2_BTN_GR,       2, 0x04 },
    { SWITCH2_BTN_GL,       2, 0x08 },
    { SWITCH2_BTN_C,        2, 0x10 },
    // SL / SR / 充電グリップ は Switch 2 Pro Controller に存在しないため読み替え先なし
};

static void translate_buttons(uint32_t buttons, uint8_t * dst){
    uint8_t i;
    dst[0] = 0;
    dst[1] = 0;
    dst[2] = 0;
    for (i = 0; i < (sizeof(button_map) / sizeof(button_map[0])); i++){
        if ((buttons & button_map[i].src) == 0) continue;
        dst[button_map[i].index] |= button_map[i].mask;
    }
}

//----------------------------------------------------------
// 公開 API
//----------------------------------------------------------
static bool input_reports_active;

bool SWITCH2LIB_API gamepad_paired(void){
    // 「今 Switch 2 へ入力を送れる状態か」= 接続あり かつ 本体が入力レポートを購読済み
    return input_reports_active && (con_handle != HCI_CON_HANDLE_INVALID);
}

void SWITCH2LIB_API send_button(uint32_t button_status, uint32_t press_time){
    UNUSED(press_time);
    // 値が変わったときだけ記録する。BTSTACK_HCI_DUMP=1 のときパケットログに残るので、
    // 「ホストアプリが本当に入力を渡しているか」を後から確認できる
    if (button_status != button_flg){
        log_info("API send_button: 0x%08x", (unsigned int) button_status);
    }
    button_flg = button_status;
}

static uint16_t clamp_stick(uint32_t value){
    return (value > 0x0fff) ? 0x0fff : (uint16_t) value;
}

void SWITCH2LIB_API send_stick_r(uint32_t stick_horizontal, uint32_t stick_vertical, uint32_t press_time){
    UNUSED(press_time);
    if ((clamp_stick(stick_horizontal) != stick_r_x) || (clamp_stick(stick_vertical) != stick_r_y)){
        log_info("API send_stick_r: %u %u", (unsigned int) stick_horizontal, (unsigned int) stick_vertical);
    }
    stick_r_x = clamp_stick(stick_horizontal);
    stick_r_y = clamp_stick(stick_vertical);
}

void SWITCH2LIB_API send_stick_l(uint32_t stick_horizontal, uint32_t stick_vertical, uint32_t press_time){
    UNUSED(press_time);
    if ((clamp_stick(stick_horizontal) != stick_l_x) || (clamp_stick(stick_vertical) != stick_l_y)){
        log_info("API send_stick_l: %u %u", (unsigned int) stick_horizontal, (unsigned int) stick_vertical);
    }
    stick_l_x = clamp_stick(stick_horizontal);
    stick_l_y = clamp_stick(stick_vertical);
}

void SWITCH2LIB_API send_gyro(int16_t gyro1, int16_t gyro2, int16_t gyro3){
    gyro1_flg = gyro1;
    gyro2_flg = gyro2;
    gyro3_flg = gyro3;
}

void SWITCH2LIB_API send_accel(int16_t accel_x, int16_t accel_y, int16_t accel_z){
    accel_x_flg = accel_x;
    accel_y_flg = accel_y;
    accel_z_flg = accel_z;
}

void SWITCH2LIB_API send_padcolor(uint32_t pad_color, uint32_t button_color, uint32_t leftgrip_color,
                                  uint32_t rightgrip_color){
    // フラッシュ 0x13019 以降に 本体 / ボタン / ハイライト / グリップ の 4 色が並ぶ。
    // バイト順は btkeyLib と揃えてあるので、同じ引数で同じ色になる
    const uint32_t colors[4] = { pad_color, button_color, leftgrip_color, rightgrip_color };
    int i;

    for (i = 0; i < 4; i++){
        uint8_t * dst = &flash_013000[FLASH_COLOR_OFFSET + (i * 3)];
        dst[0] = (colors[i] >> 0)  & 0xFF;
        dst[1] = (colors[i] >> 8)  & 0xFF;
        dst[2] = (colors[i] >> 16) & 0xFF;
    }
}

bool SWITCH2LIB_API get_rumble(void){
    if (!rumble_seen) return false;
    // 振動データが途切れて一定時間経ったら止まったとみなす
    if (btstack_time_delta(btstack_run_loop_get_time_ms(), rumble_last_ms) > RUMBLE_HOLD_MS){
        rumble_seen = false;
        return false;
    }
    return true;
}

void SWITCH2LIB_API rumble_register(uint32_t key){
    rumble_bflag = key;
}

bool SWITCH2LIB_API switch2_motion_supported(void){
    return true;
}

bool SWITCH2LIB_API switch2_amiibo_supported(void){
    return true;
}

// 読み込みを受け付ける最大サイズ (572 byte = 生ダンプ + originality signature)
#define AMIIBO_FILE_MAX_SIZE SWITCH2_NFC_EXTENDED_DUMP_SIZE

void SWITCH2LIB_API send_amiibo(const char * path){
    uint8_t dump[AMIIBO_FILE_MAX_SIZE];
    const char * error = NULL;
    size_t len;
    FILE * fp;

    // path == NULL は「amiibo を離す」の意味
    if (path == NULL){
        switch2_nfc_clear(&nfc_tag);
        nfc_status = NFC_STATUS_NO_TAG;
        nfc_detail = NFC_DETAIL_NO_TAG;
        nfc_read_buffer_valid = false;
        LOG("amiibo を取り外し\n");
        return;
    }

#ifdef _WIN32
    if (fopen_s(&fp, path, "rb") != 0){
        LOG("amiibo ファイルを開けない: %s\n", path);
        return;
    }
#else
    fp = fopen(path, "rb");
    if (fp == NULL){
        LOG("amiibo ファイルを開けない: %s\n", path);
        return;
    }
#endif
    len = fread(dump, sizeof(uint8_t), sizeof(dump), fp);
    fclose(fp);

    if (!switch2_nfc_load(&nfc_tag, dump, len, &error)){
        LOG("amiibo を読み込めない (%u byte): %s\n", (unsigned) len, error);
        return;
    }

    // 新しいタグを置いた扱いにする
    nfc_status = NFC_STATUS_SELECTED;
    nfc_detail = 0x00;
    nfc_read_buffer_valid = false;
    nfc_write_mode = false;
    memset(nfc_write_coverage, 0, sizeof(nfc_write_coverage));

    LOG("amiibo を読み込み: %s (%u byte, 署名は%s)\n", path, (unsigned) len,
        nfc_tag.signature_from_file ? "ダンプ内のもの" : "代替値");
    log_hex("  UID", nfc_tag.uid, sizeof(nfc_tag.uid));
}

bool SWITCH2LIB_API switch2_amiibo_modified(void){
    return nfc_tag.loaded && nfc_tag.modified;
}

bool SWITCH2LIB_API switch2_amiibo_save(const char * path){
    FILE * fp;
    size_t written;

    if (!nfc_tag.loaded || (path == NULL)) return false;

#ifdef _WIN32
    if (fopen_s(&fp, path, "wb") != 0) return false;
#else
    fp = fopen(path, "wb");
    if (fp == NULL) return false;
#endif
    written = fwrite(nfc_tag.raw, sizeof(uint8_t), SWITCH2_NFC_RAW_DUMP_SIZE, fp);
    fclose(fp);

    if (written != SWITCH2_NFC_RAW_DUMP_SIZE) return false;
    LOG("amiibo を保存: %s\n", path);
    return true;
}

void SWITCH2LIB_API switch2_set_debug(bool enabled){
    log_enabled = enabled;
}

bool SWITCH2LIB_API console_bonded(void){
    return bonded_console_valid;
}

//----------------------------------------------------------
// GATT データベースの構築
//
// 実機と同じハンドルになるように、実機の属性テーブルと同じ順序で積む。
// キャラクタリスティックは宣言 + 値の 2 ハンドル、NOTIFY 付きは CCCD が
// 自動で足されるため、並べるだけで実機と一致する。
//
// uuid128 のキャラクタリスティックには全て ATT_PROPERTY_DYNAMIC が要る。
// 付け忘れると att_db_util が静的な値として扱い、読み書きのコールバックが呼ばれない
//----------------------------------------------------------
static void build_gatt_db(void){
    att_db_util_init();

    // --- 0x0001: 用途不明サービス ---
    att_db_util_add_service_uuid128(uuid_svc_unknown);
    att_db_util_add_characteristic_uuid128(uuid_unknown_read1, ATT_PROPERTY_READ | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_db_util_add_characteristic_uuid128(uuid_unknown_write, ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_db_util_add_characteristic_uuid128(uuid_unknown_read2, ATT_PROPERTY_READ | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // --- 0x0008: メインサービス ---
    att_db_util_add_service_uuid128(uuid_svc_main);

    // 0x000a 共通入力レポート (+ CCCD 0x000b, 記述子 0x000c)
    att_db_util_add_characteristic_uuid128(uuid_input_common, ATT_PROPERTY_READ | ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_db_util_add_descriptor_uuid128(uuid_desc_input,
                                       ATT_PROPERTY_READ | ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC,
                                       ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x000e Pro Controller 入力レポート (+ CCCD 0x000f, 記述子 0x0010)
    att_db_util_add_characteristic_uuid128(uuid_input_procon, ATT_PROPERTY_READ | ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_db_util_add_descriptor_uuid128(uuid_desc_input,
                                       ATT_PROPERTY_READ | ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC,
                                       ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x0012 振動 (出力レポート 0x02)
    att_db_util_add_characteristic_uuid128(uuid_rumble, ATT_PROPERTY_WRITE_WITHOUT_RESPONSE | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x0014 基本コマンド
    att_db_util_add_characteristic_uuid128(uuid_cmd_basic, ATT_PROPERTY_WRITE_WITHOUT_RESPONSE | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x0016 コマンド + HD 振動  ← ペアリングのサブコマンドはここに来る
    att_db_util_add_characteristic_uuid128(uuid_cmd_rumble, ATT_PROPERTY_WRITE_WITHOUT_RESPONSE | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x0018 ファームウェア更新用の大きなコマンド
    att_db_util_add_characteristic_uuid128(uuid_cmd_firmware, ATT_PROPERTY_WRITE_WITHOUT_RESPONSE | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x001a コマンド応答 (+ CCCD 0x001b, 記述子 0x001c)
    att_db_util_add_characteristic_uuid128(uuid_cmd_resp, ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_db_util_add_descriptor_uuid128(uuid_desc_resp,
                                       ATT_PROPERTY_READ | ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC,
                                       ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x001e 拡張コマンド応答 (+ CCCD 0x001f, 記述子 0x0020)
    att_db_util_add_characteristic_uuid128(uuid_cmd_resp_ext, ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_db_util_add_descriptor_uuid128(uuid_desc_resp,
                                       ATT_PROPERTY_READ | ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC,
                                       ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x0022 用途不明の通知 (+ CCCD 0x0023, 記述子 0x0024)
    att_db_util_add_characteristic_uuid128(uuid_notify_d3bd, ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_db_util_add_descriptor_uuid128(uuid_desc_resp,
                                       ATT_PROPERTY_READ | ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC,
                                       ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x0026 (+ CCCD 0x0027, 記述子 0x0028)
    att_db_util_add_characteristic_uuid128(uuid_notify_fde, ATT_PROPERTY_READ | ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_db_util_add_descriptor_uuid128(uuid_desc_input,
                                       ATT_PROPERTY_READ | ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC,
                                       ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // 0x002a
    att_db_util_add_characteristic_uuid128(uuid_write_fdf, ATT_PROPERTY_WRITE_WITHOUT_RESPONSE | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    // 0x002c
    att_db_util_add_characteristic_uuid128(uuid_rumble2, ATT_PROPERTY_WRITE_WITHOUT_RESPONSE | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    // 0x002e (+ CCCD 0x002f, 記述子 0x0030)
    att_db_util_add_characteristic_uuid128(uuid_input_extra, ATT_PROPERTY_READ | ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_db_util_add_descriptor_uuid128(uuid_desc_input,
                                       ATT_PROPERTY_READ | ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC,
                                       ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    // 0x0032
    att_db_util_add_characteristic_uuid128(uuid_cmd_rumble2, ATT_PROPERTY_WRITE_WITHOUT_RESPONSE | ATT_PROPERTY_DYNAMIC,
                                           ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);

    // --- 0x0033: Generic Access (実機では最後に来る) ---
    att_db_util_add_service_uuid16(ORG_BLUETOOTH_SERVICE_GENERIC_ACCESS);
    att_db_util_add_characteristic_uuid16(ORG_BLUETOOTH_CHARACTERISTIC_GAP_DEVICE_NAME,
                                          ATT_PROPERTY_READ, ATT_SECURITY_NONE, ATT_SECURITY_NONE,
                                          (uint8_t *) device_name, (uint16_t) strlen(device_name));
    att_db_util_add_characteristic_uuid16(ORG_BLUETOOTH_CHARACTERISTIC_GAP_APPEARANCE,
                                          ATT_PROPERTY_READ, ATT_SECURITY_NONE, ATT_SECURITY_NONE,
                                          appearance_value, sizeof(appearance_value));

    // --- 0x0038: Generic Attribute (実機同様、子属性を持たない) ---
    att_db_util_add_service_uuid16(ORG_BLUETOOTH_SERVICE_GENERIC_ATTRIBUTE);
}

//----------------------------------------------------------
// コマンド応答
//----------------------------------------------------------
static void queue_response(uint8_t cmd, uint8_t sub, const uint8_t * data, uint16_t data_len){
    uint16_t pos;
    btstack_assert((RSP_PAD_LEN + PKT_HEADER_LEN + data_len) <= sizeof(response_buffer));

    memset(response_buffer, 0, RSP_PAD_LEN);
    pos = RSP_PAD_LEN;
    response_buffer[pos++] = cmd;
    response_buffer[pos++] = PKT_DIR_RESPONSE;
    response_buffer[pos++] = PKT_TRANSPORT_BT;
    response_buffer[pos++] = sub;
    response_buffer[pos++] = RSP_HDR_BYTE4;
    response_buffer[pos++] = RSP_HDR_ACK;
    response_buffer[pos++] = 0x00;
    response_buffer[pos++] = 0x00;
    if (data_len > 0){
        memcpy(&response_buffer[pos], data, data_len);
        pos += data_len;
    }
    response_len = pos;
    response_pending = true;
    att_server_request_can_send_now_event(con_handle);
}


//----------------------------------------------------------
// NFC (amiibo) コマンド 0x01
//
// 本体の流れ:
//   0x03 スキャン開始 → (約 40ms 後にレポートの NFC 状態が進む)
//   0x05 状態取得     → タグの UID を返す
//   0x06 操作開始     → 要求の byte 10..18 を控えて 622 byte を組み立てる
//   0x15 バッファ読出 → offset 指定で 70 byte ずつ返す
//   0x14 書き込み     → 454 byte のステージング像を offset 指定で受け取る
//   0x08 書き込み確定 → ステージング像をダンプへ反映
//   0x04 スキャン終了
//
// 622 byte を一度に返せないのは、本体が張る ATT MTU が 512 byte だから。
// 実機も offset 指定の分割読み出しで応じている
//----------------------------------------------------------

// 入力レポート [12] の 3bit イベント状態を 1 つ進める予約を入れる
static void nfc_schedule_hid_event(uint32_t delay_ms){
    nfc_hid_event_pending = true;
    nfc_hid_event_due_ms = btstack_run_loop_get_time_ms() + delay_ms;
}

// 入力レポートを組み立てるたびに呼ばれ、期限が来ていれば状態を進める
static uint8_t nfc_report_state(void){
    if (nfc_hid_event_pending
        && (btstack_time_delta(btstack_run_loop_get_time_ms(), nfc_hid_event_due_ms) >= 0)){
        nfc_hid_state = (uint8_t) ((nfc_hid_state + 1u) & 0x07u);
        nfc_hid_event_pending = false;
        LOG("  [NFC] レポート状態を %u へ\n", nfc_hid_state);
    }
    return nfc_hid_state;
}

static void nfc_reset(void){
    nfc_status = nfc_tag.loaded ? NFC_STATUS_SELECTED : NFC_STATUS_NO_TAG;
    nfc_detail = nfc_tag.loaded ? 0x00 : NFC_DETAIL_NO_TAG;
    nfc_hid_state = 0;
    nfc_hid_event_pending = false;
    nfc_scan_active = false;
    nfc_write_mode = false;
    nfc_read_buffer_valid = false;
    memset(nfc_write_coverage, 0, sizeof(nfc_write_coverage));
}

// 0x06 の要求に載っている UID が全て 0 か (= 読み出し要求)
static bool nfc_request_uid_is_zero(const uint8_t * data, uint16_t len){
    uint8_t i;
    if (len < 9) return false;
    for (i = 2; i < 9; i++){
        if (data[i] != 0) return false;
    }
    return true;
}

static bool nfc_request_uid_matches(const uint8_t * data, uint16_t len){
    if (len < 9) return false;
    return memcmp(&data[2], nfc_tag.uid, SWITCH2_NFC_UID_SIZE) == 0;
}

static void handle_nfc_command(uint8_t sub, const uint8_t * data, uint16_t len){
    uint8_t payload[SWITCH2_NFC_STATUS_PAYLOAD_SIZE];
    const char * error = NULL;

    switch (sub){
        case 0x03:      // スキャン開始
            nfc_scan_active = true;
            if (nfc_tag.loaded && !nfc_write_mode){
                nfc_status = NFC_STATUS_SELECTED;
                nfc_detail = 0x00;
                nfc_schedule_hid_event(NFC_HID_EVENT_DELAY_MS);
            }
            LOG("  [0x01/03] NFC スキャン開始 (タグ %s)\n", nfc_tag.loaded ? "あり" : "なし");
            queue_response(0x01, sub, NULL, 0);
            break;

        case 0x04:      // スキャン終了
            nfc_scan_active = false;
            LOG("  [0x01/04] NFC スキャン終了\n");
            queue_response(0x01, sub, NULL, 0);
            break;

        case 0x05:      // 状態取得
            switch2_nfc_build_status(&nfc_tag, nfc_tag.loaded, nfc_status, nfc_detail, payload);
            LOG("  [0x01/05] 状態取得 → 0x%02x%02x\n", payload[0], payload[1]);
            queue_response(0x01, sub, payload, SWITCH2_NFC_STATUS_PAYLOAD_SIZE);
            break;

        case 0x06:      // 操作開始。読み出しか書き込み準備かがここで決まる
            if (!nfc_tag.loaded || (len < 19) || (data[0] != 0xD0) || (data[1] != 0x07)){
                LOG("  [0x01/06] 操作開始: タグ無し、または記述子が不正\n");
                nfc_status = NFC_STATUS_NO_TAG;
                nfc_detail = NFC_DETAIL_NO_TAG;
                queue_response(0x01, sub, NULL, 0);
                break;
            }
            // UID が 0 なら読み出し、自分の UID なら書き込み準備
            if (nfc_request_uid_is_zero(data, len)){
                nfc_write_mode = false;
            } else if (nfc_request_uid_matches(data, len)){
                nfc_write_mode = true;
            } else {
                LOG("  [0x01/06] 操作開始: UID が一致しない\n");
                nfc_status = NFC_STATUS_NO_TAG;
                nfc_detail = NFC_DETAIL_NO_TAG;
                queue_response(0x01, sub, NULL, 0);
                break;
            }
            memcpy(nfc_operation_metadata, &data[10], SWITCH2_NFC_OPERATION_META_SIZE);
            nfc_read_buffer_valid = switch2_nfc_build_read_payload(
                &nfc_tag, nfc_operation_metadata, nfc_write_mode, nfc_read_buffer);
            if (nfc_read_buffer_valid){
                nfc_status = NFC_STATUS_OPERATION;
                nfc_detail = 0x00;
                memset(nfc_write_coverage, 0, sizeof(nfc_write_coverage));
                nfc_schedule_hid_event(NFC_HID_EVENT_DELAY_MS);
            }
            LOG("  [0x01/06] 操作開始 (%s)\n", nfc_write_mode ? "書き込み準備" : "読み出し");
            queue_response(0x01, sub, NULL, 0);
            break;

        case 0x15: {    // バッファ読み出し。offset 指定で 70 byte ずつ
            uint16_t offset;
            size_t   chunk_len = 0;
            uint8_t  chunk[SWITCH2_NFC_CHUNK_PAYLOAD_SIZE];

            if (!nfc_read_buffer_valid || (len < 2)){
                LOG("  [0x01/15] バッファ未準備\n");
                queue_response(0x01, sub, NULL, 0);
                break;
            }
            offset = little_endian_read_16(data, 0);
            if (!switch2_nfc_build_chunk(nfc_read_buffer, sizeof(nfc_read_buffer),
                                         offset, chunk, &chunk_len)){
                LOG("  [0x01/15] offset 0x%04x は範囲外\n", offset);
                queue_response(0x01, sub, NULL, 0);
                break;
            }
            LOG("  [0x01/15] offset 0x%04x から %u byte%s\n",
                offset, (unsigned) (chunk_len - SWITCH2_NFC_CHUNK_HEADER_SIZE),
                chunk[0] ? " (最終)" : "");
            queue_response(0x01, sub, chunk, (uint16_t) chunk_len);
            break;
        }

        case 0x14: {    // 書き込みバッファ。454 byte を offset 指定で受け取る
            // 実機の要求は [0..1] offset / [2..3] 長さ / [4..] データ
            uint16_t offset;
            uint16_t copy_len;

            if (len < 4){
                queue_response(0x01, sub, NULL, 0);
                break;
            }
            offset   = little_endian_read_16(data, 0);
            copy_len = little_endian_read_16(data, 2);
            if (copy_len > (len - 4)) copy_len = len - 4;

            if ((offset < SWITCH2_NFC_WRITE_STAGING_SIZE)
                && (copy_len <= (SWITCH2_NFC_WRITE_STAGING_SIZE - offset))){
                memcpy(&nfc_write_staging[offset], &data[4], copy_len);
                memset(&nfc_write_coverage[offset], 1, copy_len);
                LOG("  [0x01/14] 書き込みバッファ offset 0x%04x に %u byte\n", offset, copy_len);
            } else {
                LOG("  [0x01/14] offset 0x%04x / %u byte は範囲外\n", offset, copy_len);
            }
            queue_response(0x01, sub, NULL, 0);
            break;
        }

        case 0x0c:      // 用途不明。実機は決まった 4 byte を返す
            {
                static const uint8_t response_010c[] = { 0x61, 0x12, 0x50, 0x0d };
                LOG("  [0x01/0c] 固定応答を返信\n");
                queue_response(0x01, sub, response_010c, sizeof(response_010c));
            }
            break;

        case 0x08: {    // 書き込み確定
            bool covered = true;
            uint16_t i;
            for (i = 0; i < SWITCH2_NFC_WRITE_STAGING_SIZE; i++){
                if (nfc_write_coverage[i] == 0){
                    covered = false;
                    break;
                }
            }
            if (!covered){
                LOG("  [0x01/08] 書き込みステージングが未完\n");
            } else if (switch2_nfc_apply_write(&nfc_tag, nfc_write_staging, &error)){
                nfc_status = NFC_STATUS_WRITE_DONE;
                nfc_detail = 0x00;
                nfc_schedule_hid_event(NFC_HID_EVENT_DELAY_MS);
                LOG("  [0x01/08] amiibo への書き戻しを反映\n");
            } else {
                LOG("  [0x01/08] 書き戻しに失敗: %s\n", error);
            }
            memset(nfc_write_coverage, 0, sizeof(nfc_write_coverage));
            queue_response(0x01, sub, NULL, 0);
            break;
        }

        default:
            LOG("  [0x01/%02x] 未対応の NFC サブコマンド\n", sub);
            queue_response(0x01, sub, NULL, 0);
            break;
    }
}

//----------------------------------------------------------
// 入力レポートの送信
//----------------------------------------------------------
static btstack_timer_source_t input_report_timer;
static uint8_t  input_report_counter;
static uint32_t input_reports_sent;
static uint32_t input_report_interval_ms = INPUT_REPORT_INTERVAL_DEFAULT_MS;

// 接続間隔 (1.25ms 単位) を入力レポートの送信間隔へ変換する
static void set_report_interval_from_conn_interval(uint16_t conn_interval){
    uint32_t ms;
    if (conn_interval == 0) return;
    ms = ((uint32_t) conn_interval * 5u + 3u) / 4u;   // 切り上げて ms へ
    if (ms < 1) ms = 1;
    input_report_interval_ms = ms;
}

static void send_input_report(void){
    uint8_t report[INPUT_REPORT_SIZE];
    uint32_t buttons = button_flg;

    // 振動を受信している間は登録されたボタンを押下扱いにする (btkeyLib と同じ挙動)
    if ((rumble_bflag != 0) && get_rumble()){
        buttons |= rumble_bflag;
    }

    // 送れないタイミングで組み立てると、カウンタとモーションの時刻だけが進んで
    // 実際には出ていかない。実機のカウンタは 1 レポートにつき必ず +1 なので、
    // 送信できることを確かめてから作る
    if (!att_server_can_send_packet_now(con_handle)) return;

    memset(report, 0, sizeof(report));
    report[0] = input_report_counter;
    report[1] = POWER_INFO_DEFAULT;
    translate_buttons(buttons, &report[2]);
    pack_stick(&report[5], stick_l_x, stick_l_y);
    pack_stick(&report[8], stick_r_x, stick_r_y);
    report[11] = ((feature_flags & 0x20) != 0) ? 0x38 : 0x30;
    report[12] = nfc_report_state();    // NFC のイベント状態 (0-7 を巡回)
    report[13] = 0x00;                  // ヘッドセット状態

    // 本体がモーションを要求している間だけ 30 byte のキャリアを載せる
    if ((feature_flags & FEATURE_BIT_MOTION) != 0){
        const int16_t accel[3] = { accel_x_flg, accel_y_flg, accel_z_flg };
        const int16_t gyro[3]  = { gyro1_flg, gyro2_flg, gyro3_flg };
        switch2_motion_update(&motion_state, accel, gyro, switch2_motion_now_us());
        if (motion_state.carrier_valid){
            report[14] = SWITCH2_MOTION_CARRIER_SIZE;
            memcpy(&report[15], motion_state.carrier, SWITCH2_MOTION_CARRIER_SIZE);
        }
    }

    if (att_server_notify(con_handle, INPUT_REPORT_HANDLE, report, sizeof(report)) == ERROR_CODE_SUCCESS){
        input_report_counter++;
        input_reports_sent++;
        if (input_reports_sent <= 3){
            log_hex("  入力レポート", report, sizeof(report));
        } else if ((input_reports_sent % 200) == 0){
            LOG("  入力レポート送信中: %" PRIu32 " 件\n", input_reports_sent);
        }
    }
}

static void input_report_timer_handler(btstack_timer_source_t * ts){
    if (!input_reports_active || (con_handle == HCI_CON_HANDLE_INVALID)) return;
    send_input_report();
    btstack_run_loop_set_timer(ts, input_report_interval_ms);
    btstack_run_loop_add_timer(ts);
}

static void input_reports_start(void){
    if (input_reports_active) return;
    input_report_counter = 0;
    input_reports_sent = 0;
    input_reports_active = true;
    LOG("入力レポートの送信を開始 (%" PRIu32 " ms 間隔、handle 0x%04x)\n",
        input_report_interval_ms, INPUT_REPORT_HANDLE);
    btstack_run_loop_set_timer_handler(&input_report_timer, &input_report_timer_handler);
    btstack_run_loop_set_timer(&input_report_timer, input_report_interval_ms);
    btstack_run_loop_add_timer(&input_report_timer);
}

static void input_reports_stop(void){
    if (!input_reports_active) return;
    input_reports_active = false;
    btstack_run_loop_remove_timer(&input_report_timer);
    LOG("入力レポートの送信を停止 (計 %" PRIu32 " 件)\n", input_reports_sent);
}

//----------------------------------------------------------
// アドバタイズ
//----------------------------------------------------------

/**
 * ボンド済みの本体アドレスを取り出して控えておく。
 * 再接続アドバタイズの宛先と wake_console() の可否判定に使う
 */
static void refresh_bonded_console(void){
    int i;
    int max_count = le_device_db_max_count();

    bonded_console_valid = false;
    for (i = 0; i < max_count; i++){
        int       entry_addr_type;
        bd_addr_t entry_addr;
        sm_key_t  entry_irk;
        le_device_db_info(i, &entry_addr_type, entry_addr, entry_irk);
        if (entry_addr_type == BD_ADDR_TYPE_UNKNOWN) continue;
        memcpy(bonded_console_addr, entry_addr, sizeof(bd_addr_t));
        bonded_console_valid = true;
        return;
    }
}

/**
 * 保存済みのボンドを破棄する。本体側の鍵と食い違って MIC 失敗が続くときに使う
 */
static void forget_bond(void){
    int i;
    int max_count = le_device_db_max_count();

    for (i = 0; i < max_count; i++){
        int       entry_addr_type;
        bd_addr_t entry_addr;
        sm_key_t  entry_irk;
        le_device_db_info(i, &entry_addr_type, entry_addr, entry_irk);
        if (entry_addr_type == BD_ADDR_TYPE_UNKNOWN) continue;
        le_device_db_remove(i);
    }
    bonded_console_valid  = false;
    pairing_ltk_valid     = false;
    registration_complete = false;
}

/**
 * アドバタイズを用途に応じて切り替える。
 *
 * 実機はペアリング前はアドレス欄を 0 埋めした発見用を出し、ペアリング後は
 * 本体の BD_ADDR を逆順で載せた再接続用を出す。載せるのはコントローラー自身
 * ではなく本体のアドレス。発見用のままだと本体は毎回新規コントローラーとして
 * 扱い、ペアリングを延々とやり直す
 */
static void set_advertisement_mode(adv_mode_t mode){
    if ((mode != ADV_MODE_DISCOVERY) && bonded_console_valid){
        reverse_bd_addr(bonded_console_addr, &adv_data[ADV_OFFSET_BD_ADDR]);
        adv_data[ADV_OFFSET_TYPE] = (mode == ADV_MODE_WAKE) ? ADV_TYPE_WAKE : ADV_TYPE_NORMAL;
        LOG("アドバタイズを%s用に切り替え (宛先 %s)\n",
            (mode == ADV_MODE_WAKE) ? "本体復帰" : "再接続", bd_addr_to_str(bonded_console_addr));
    } else {
        memset(&adv_data[ADV_OFFSET_BD_ADDR], 0, 6);
        adv_data[ADV_OFFSET_TYPE] = ADV_TYPE_NORMAL;
        LOG("アドバタイズを発見用に設定\n");
    }
    gap_advertisements_set_data(sizeof(adv_data), adv_data);
}

static void wake_stop(void){
    if (!wake_advertising) return;
    wake_advertising = false;
    btstack_run_loop_remove_timer(&wake_timer);
}

static void wake_timer_handler(btstack_timer_source_t * ts){
    UNUSED(ts);
    if (!wake_advertising) return;
    wake_advertising = false;
    LOG("本体復帰アドバタイズを終了、再接続用へ戻す\n");
    set_advertisement_mode(ADV_MODE_RECONNECT);
}

// wake_console() から run loop 上で実行される
static void wake_execute(void * context){
    UNUSED(context);
    wake_request_pending = false;

    if (con_handle != HCI_CON_HANDLE_INVALID) return;
    if (!bonded_console_valid) return;

    LOG("本体復帰アドバタイズを開始 (種別 0x%02x)\n", ADV_TYPE_WAKE);
    wake_advertising = true;
    set_advertisement_mode(ADV_MODE_WAKE);
    gap_advertisements_enable(1);

    btstack_run_loop_set_timer_handler(&wake_timer, &wake_timer_handler);
    btstack_run_loop_remove_timer(&wake_timer);
    btstack_run_loop_set_timer(&wake_timer, WAKE_ADV_DURATION_MS);
    btstack_run_loop_add_timer(&wake_timer);
}

bool SWITCH2LIB_API wake_console(void){
    if (con_handle != HCI_CON_HANDLE_INVALID) return false;
    if (!bonded_console_valid) return false;
    if (wake_request_pending) return true;

    // 別スレッドから呼ばれても安全なように、実処理は run loop へ委譲する
    wake_request_pending = true;
    wake_callback_registration.callback = &wake_execute;
    wake_callback_registration.context = NULL;
    btstack_run_loop_execute_on_main_thread(&wake_callback_registration);
    return true;
}

/**
 * 導出した LTK を LE Device DB に登録する。
 *
 * 本体はペアリング完了後に一度切断し、ボンド済みデバイスとして繋ぎ直してから
 * リンクを暗号化する。btstack の SM は LTK 要求を受けたとき、まず相手が
 * LE Device DB に居ること (IRK_LOOKUP_SUCCEEDED) を確認してから鍵を取り出すため
 * (sm.c:3023)、ここで登録しておかないと sm_register_ltk_callback() まで到達しない。
 *
 * EDIV/RAND を 0 で登録すると LE Secure Connections のボンドとして扱われ、
 * 本体が EDIV=0/RAND=0 で暗号化を開始したときにそのまま鍵が返る。
 */
static void store_bonding(void){
    sm_key_t ltk;
    sm_key_t empty_irk;
    uint8_t  zero_rand[8];
    int index;
    int i;
    int max_count;

    if (!pairing_ltk_valid){
        LOG("  LTK 未確定のためボンド登録をスキップ\n");
        return;
    }

    // 無線上は下位バイト先頭。btstack は自然順で扱う
    reverse_128(pairing_ltk, ltk);
    memset(empty_irk, 0, sizeof(empty_irk));
    memset(zero_rand, 0, sizeof(zero_rand));

    // 同じ本体と何度もペアリングすると DB を使い切ってしまうため、
    // 既存エントリがあれば追加せずに鍵だけ更新する
    index = -1;
    max_count = le_device_db_max_count();
    for (i = 0; i < max_count; i++){
        int       entry_addr_type;
        bd_addr_t entry_addr;
        sm_key_t  entry_irk;
        le_device_db_info(i, &entry_addr_type, entry_addr, entry_irk);
        if (entry_addr_type == BD_ADDR_TYPE_UNKNOWN) continue;
        if (entry_addr_type != (int) peer_address_type) continue;
        if (memcmp(entry_addr, peer_address, sizeof(bd_addr_t)) != 0) continue;
        index = i;
        break;
    }
    if (index < 0){
        index = le_device_db_add(peer_address_type, peer_address, empty_irk);
    }
    if (index < 0){
        LOG("  LE Device DB がいっぱいでボンドを登録できない\n");
        return;
    }
    le_device_db_encryption_set(index, 0, zero_rand, ltk, 16,
                                0 /* authenticated */, 0 /* authorized */, 1 /* secure connection */);
    LOG("  ボンドを登録: %s (addr type %u), index %d\n",
        bd_addr_to_str(peer_address), peer_address_type, index);
    refresh_bonded_console();
    // アドバタイズの切り替えは切断後に行う。接続中に HCI コマンドを挟むと
    // 直後の 0x15/03 応答が遅れ、本体にペアリング失敗と判断される
}

//----------------------------------------------------------
// ペアリング (コマンド 0x15)
//----------------------------------------------------------

// サブコマンド 0x02 の AES 計算完了
static void handle_challenge_result(void * arg){
    UNUSED(arg);
    uint8_t data[17];
    data[0] = 0x01;
    memcpy(&data[1], aes_ciphertext, 16);
    LOG("  チャレンジ応答を返信\n");
    queue_response(0x15, 0x02, data, sizeof(data));
}

static void handle_pairing_command(uint8_t sub, const uint8_t * data, uint16_t len){
    uint8_t response[17];
    bd_addr_t local_addr;
    uint8_t i;

    switch (sub){
        case 0x01:      // アドレス交換
            LOG("  [0x15/01] アドレス交換: 本体から %u 件\n", (len >= 2) ? data[1] : 0);
            gap_local_bd_addr(local_addr);
            response[0] = 0x01;
            response[1] = 0x04;
            response[2] = 0x01;
            // 無線上は下位バイト先頭
            reverse_bd_addr(local_addr, &response[3]);
            queue_response(0x15, 0x01, response, 9);
            break;

        case 0x04:      // 鍵交換: 本体の公開鍵 A1 を受け取り、固定鍵 B1 を返す
            if (len < 17){
                LOG("  [0x15/04] 鍵交換: データが短い (%u)\n", len);
                break;
            }
            for (i = 0; i < 16; i++){
                pairing_ltk[i] = data[1 + i] ^ device_public_key[i];
            }
            pairing_ltk_valid = true;
            LOG("  [0x15/04] 鍵交換: LTK = A1 ^ B1 を導出\n");
            response[0] = 0x01;
            memcpy(&response[1], device_public_key, 16);
            queue_response(0x15, 0x04, response, 17);
            break;

        case 0x02:      // チャレンジ: AES-128-ECB(key=reverse(LTK), plaintext=reverse(A2))
            if ((len < 17) || !pairing_ltk_valid){
                LOG("  [0x15/02] チャレンジ: LTK 未確定またはデータ不足\n");
                break;
            }
            LOG("  [0x15/02] チャレンジ受信、AES 計算中\n");
            reverse_128(pairing_ltk, aes_key);
            reverse_128(&data[1], aes_plaintext);
            btstack_crypto_aes128_encrypt(&aes_request, aes_key, aes_plaintext, aes_ciphertext,
                                          &handle_challenge_result, NULL);
            break;

        case 0x03:      // 完了
            LOG("  [0x15/03] ペアリング完了\n");
            store_bonding();
            response[0] = 0x01;
            queue_response(0x15, 0x03, response, 1);
            break;

        default:
            LOG("  [0x15/%02x] 未対応のペアリングサブコマンド\n", sub);
            queue_response(0x15, sub, NULL, 0);
            break;
    }
}

//----------------------------------------------------------
// フラッシュ読み出し (コマンド 0x02 サブコマンド 0x04)
//----------------------------------------------------------
static void handle_flash_read(const uint8_t * data, uint16_t len){
    uint8_t response[80];
    uint8_t read_len;
    uint32_t address;
    uint8_t i;

    if (len < 8){
        LOG("  [0x02/04] フラッシュ読み出し: データが短い\n");
        return;
    }
    read_len = data[0];
    address = little_endian_read_32(data, 4);
    if (read_len > 64) read_len = 64;

    memset(response, 0, sizeof(response));
    response[0] = read_len;
    little_endian_store_32(response, 4, address);

    for (i = 0; i < (sizeof(flash_regions) / sizeof(flash_regions[0])); i++){
        if (flash_regions[i].address != address) continue;
        uint16_t copy_len = btstack_min(read_len, flash_regions[i].len);
        memcpy(&response[8], flash_regions[i].data, copy_len);
        LOG("  [0x02/04] フラッシュ 0x%06" PRIx32 " を %u byte 返信\n", address, copy_len);
        queue_response(0x02, 0x04, response, 8 + read_len);
        return;
    }
    LOG("  [0x02/04] フラッシュ 0x%06" PRIx32 " は未収録。0xff で埋めて返信\n", address);
    memset(&response[8], 0xff, read_len);
    queue_response(0x02, 0x04, response, 8 + read_len);
}

//----------------------------------------------------------
// コマンド振り分け
//----------------------------------------------------------
static void handle_command(const uint8_t * pkt, uint16_t pkt_len){
    if (pkt_len < PKT_HEADER_LEN) return;

    uint8_t cmd = pkt[0];
    uint8_t sub = pkt[3];
    const uint8_t * data = &pkt[PKT_HEADER_LEN];
    uint16_t data_len = pkt_len - PKT_HEADER_LEN;

    if (log_enabled){
        char label[64];
        snprintf(label, sizeof(label), "CMD 0x%02x/0x%02x", cmd, sub);
        if (data_len > 0){
            log_hex(label, data, data_len);
        } else {
            printf("%s (データなし)\n", label);
        }
    }

    switch (cmd){
        case 0x15:
            handle_pairing_command(sub, data, data_len);
            break;

        case 0x01:
            handle_nfc_command(sub, data, data_len);
            break;

        case 0x02:
            if (sub == 0x04){
                handle_flash_read(data, data_len);
            } else {
                queue_response(cmd, sub, NULL, 0);
            }
            break;

        case 0x16:
            // 実機は 24 byte の 0 を返す
            {
                uint8_t zeros[24];
                memset(zeros, 0, sizeof(zeros));
                queue_response(cmd, sub, zeros, sizeof(zeros));
            }
            break;

        case 0x0c:
            if (sub == 0x04){
                // 機能有効化。ここまで通れば本体側の登録は成立とみなす
                feature_flags = (data_len > 0) ? data[0] : 0;
                LOG("  [0x0c/04] 機能有効化 (flags 0x%02x) → 登録完了とみなす\n", feature_flags);
                registration_complete = true;
            }
            {
                uint8_t zeros[4];
                memset(zeros, 0, sizeof(zeros));
                queue_response(cmd, sub, zeros, sizeof(zeros));
            }
            break;

        case 0x07:
            {
                uint8_t zero = 0x00;
                queue_response(cmd, sub, &zero, 1);
            }
            break;

        case 0x10:
            // ファームウェアバージョン照会。キャプチャに実例が無いため資料の仕様で構築する。
            // フラッシュ 0x013016 の 01 06 01 をコントローラのファームウェアバージョンとみなす
            {
                uint8_t info[12] = {
                    0x02, 0x01, 0x04,   // コントローラ FW バージョン (major.minor.micro)
                    0x02,               // コントローラ種別: 02 = Pro Controller
                    12, 0x00, 0x00,   // Bluetooth パッチバージョン
                    0x00,               // padding
                    0x00, 0x02, 0x03,   // DSP ファームウェアバージョン
                    0x00                // padding
                };
                LOG("  [0x10/%02x] ファームウェア情報を返信\n", sub);
                queue_response(cmd, sub, info, sizeof(info));
            }
            break;

        case 0x0a:
        case 0x09:
            // 振動・プレイヤー LED: 実機はデータなしの ACK を返す
            queue_response(cmd, sub, NULL, 0);
            break;

        case 0x18:
            // 用途不明だが、本体が初期化の最後に投げてくる。実機は決まった 8 byte を返す。
            // データなしの ACK で済ませると、本体はコントローラーを表示はするが
            // 入力を受け付けない状態のままになる
            if (sub == 0x01){
                static const uint8_t response_1801[] = { 0x00, 0x00, 0x40, 0xf0, 0x00, 0x00, 0x60, 0x00 };
                LOG("  [0x18/01] 固定応答を返信\n");
                queue_response(cmd, sub, response_1801, sizeof(response_1801));
            } else if (sub == 0x03){
                // 実機は要求データをそのまま返す
                LOG("  [0x18/03] 要求データを反射\n");
                queue_response(cmd, sub, data, data_len);
            } else {
                queue_response(cmd, sub, NULL, 0);
            }
            break;

        case 0x11:
            // サブコマンドごとに応答長が違う。まとめて扱うと本体が拒否する
            if (sub == 0x01){
                queue_response(cmd, sub, response_1101, sizeof(response_1101));
            } else if (sub == 0x03){
                queue_response(cmd, sub, response_1103, sizeof(response_1103));
            } else {
                LOG("  [0x11/%02x] 未知のサブコマンド。データなしで応答\n", sub);
                queue_response(cmd, sub, NULL, 0);
            }
            break;

        default:
            // 実機に倣い、データなしの ACK を返す
            queue_response(cmd, sub, NULL, 0);
            break;
    }
}

//----------------------------------------------------------
// ATT サーバのコールバック
//----------------------------------------------------------
// ベンダー記述子の値。本体は入力レポートを購読する直前に 0x0010 へ 0x85 を書く
#define DESCRIPTOR_VALUE_MAX_HANDLE 0x40
static uint8_t descriptor_values[DESCRIPTOR_VALUE_MAX_HANDLE];

static bool is_vendor_descriptor(uint16_t handle){
    switch (handle){
        case 0x000c: case 0x0010: case 0x001c: case 0x0020:
        case 0x0024: case 0x0028: case 0x0030:
            return true;
        default:
            return false;
    }
}

static uint16_t att_read_callback(hci_con_handle_t connection_handle, uint16_t attribute_handle,
                                  uint16_t offset, uint8_t * buffer, uint16_t buffer_size){
    UNUSED(connection_handle);

    if (is_vendor_descriptor(attribute_handle)){
        return att_read_callback_handle_byte(descriptor_values[attribute_handle],
                                             offset, buffer, buffer_size);
    }

    switch (attribute_handle){
        case 0x0003:
            return att_read_callback_handle_blob(value_unknown_read1, sizeof(value_unknown_read1),
                                                 offset, buffer, buffer_size);
        case 0x0007:
            return att_read_callback_handle_blob(value_unknown_read2, sizeof(value_unknown_read2),
                                                 offset, buffer, buffer_size);
        default:
            LOG("ATT READ  handle 0x%04x (値なし)\n", attribute_handle);
            return 0;
    }
}

/**
 * 出力レポート 0x02 (振動) から「今 振動しているか」を判定する。
 *
 *   [0]       レポート ID (Bluetooth では常に 0)
 *   [1..16]   左 LRA の HD 振動データ
 *   [17..32]  右 LRA の HD 振動データ
 *
 * HD 振動データの符号化は未解析なので、非ゼロなら振動ありとみなす
 */
static void update_rumble_state(const uint8_t * data, uint16_t len){
    uint16_t i;
    bool active = false;

    for (i = 1; (i < len) && (i <= 32); i++){
        if (data[i] != 0){
            active = true;
            break;
        }
    }
    rumble_seen = active;
    rumble_last_ms = btstack_run_loop_get_time_ms();
}

static int att_write_callback(hci_con_handle_t connection_handle, uint16_t attribute_handle,
                              uint16_t transaction_mode, uint16_t offset, uint8_t * buffer,
                              uint16_t buffer_size){
    UNUSED(connection_handle);
    UNUSED(offset);

    if (transaction_mode != ATT_TRANSACTION_MODE_NONE) return 0;

    // ベンダー記述子。本体は入力レポートを購読する直前に 0x0010 へ 0x85 を書く。
    // 書き込みを拒否すると本体はそこで諦めて切断する
    if (is_vendor_descriptor(attribute_handle)){
        if (buffer_size > 0){
            descriptor_values[attribute_handle] = buffer[0];
        }
        LOG("ATT WRITE handle 0x%04x (記述子) : %02x\n",
            attribute_handle, (buffer_size > 0) ? buffer[0] : 0);
        return 0;
    }

    // 振動 (出力レポート 0x02)
    if (attribute_handle == RUMBLE_HANDLE){
        update_rumble_state(buffer, buffer_size);
        LOG("振動データ受信 (%u byte) → %s\n", buffer_size, rumble_seen ? "振動あり" : "停止");
        return 0;
    }

    // コマンドチャネル: 先頭のゼロパディングを飛ばして本体を取り出す
    if ((attribute_handle == 0x0016) || (attribute_handle == 0x0014) || (attribute_handle == 0x0018)){
        uint16_t pos = 0;
        while ((pos < buffer_size) && (buffer[pos] == 0)) pos++;
        if (pos >= buffer_size) return 0;
        handle_command(&buffer[pos], buffer_size - pos);
        return 0;
    }

    if (buffer_size == 2){
        LOG("ATT WRITE handle 0x%04x : %02x %02x\n", attribute_handle, buffer[0], buffer[1]);
        // 本体が入力レポートを購読したら送信を始める
        if (attribute_handle == INPUT_REPORT_CCCD){
            if ((buffer[0] & 0x01) != 0){
                input_reports_start();
            } else {
                input_reports_stop();
            }
        }
    } else {
        char label[48];
        snprintf(label, sizeof(label), "ATT WRITE handle 0x%04x", attribute_handle);
        log_hex(label, buffer, buffer_size);
    }
    return 0;
}

//----------------------------------------------------------
// LTK の差し替え
//
// 実機は SMP を使わず、独自手順で導出した LTK でリンクを暗号化する。
// btstack は再暗号化時にこのコールバックで LTK を差し替えられる
//----------------------------------------------------------
static bool get_ltk_callback(hci_con_handle_t handle, uint8_t address_type, bd_addr_t addr,
                             uint8_t * ltk){
    UNUSED(handle);
    UNUSED(address_type);
    UNUSED(addr);
    if (!pairing_ltk_valid) return false;
    reverse_128(pairing_ltk, ltk);
    LOG("独自導出した LTK を提供\n");
    return true;
}

//----------------------------------------------------------
// イベント処理
//----------------------------------------------------------
static void packet_handler(uint8_t packet_type, uint16_t channel, uint8_t * packet, uint16_t size){
    UNUSED(channel);
    UNUSED(size);

    if (packet_type != HCI_EVENT_PACKET) return;

    switch (hci_event_packet_get_type(packet)){
        case BTSTACK_EVENT_STATE:
            if (btstack_event_state_get_state(packet) != HCI_STATE_WORKING) break;
            refresh_bonded_console();
            // 既にボンドがあるなら最初から再接続用で名乗る
            if (bonded_console_valid){
                LOG("ボンド済み: %s\n", bd_addr_to_str(bonded_console_addr));
                set_advertisement_mode(ADV_MODE_RECONNECT);
            } else {
                LOG("アドバタイズ開始。Switch 2 の「コントローラー」画面から検索してください\n");
            }
            break;

        case HCI_EVENT_META_GAP: {
            bd_addr_t peer_addr;
            if (hci_event_gap_meta_get_subevent_code(packet) != GAP_SUBEVENT_LE_CONNECTION_COMPLETE) break;
            con_handle = gap_subevent_le_connection_complete_get_connection_handle(packet);
            gap_subevent_le_connection_complete_get_peer_address(packet, peer_addr);
            memcpy(peer_address, peer_addr, sizeof(bd_addr_t));
            peer_address_type = gap_subevent_le_connection_complete_get_peer_address_type(packet);
            // 復帰アドバタイズ中に繋がったら役目は終わり
            wake_stop();
            set_report_interval_from_conn_interval(
                gap_subevent_le_connection_complete_get_conn_interval(packet));
            LOG("=== LE 接続確立: %s, handle 0x%04x, interval %.2f ms ===\n",
                bd_addr_to_str(peer_addr), con_handle,
                gap_subevent_le_connection_complete_get_conn_interval(packet) * 1.25);
            break;
        }

        case HCI_EVENT_LE_META:
            // 本体はベンダー固有 HCI コマンドで接続間隔を変えてくることがある
            if (hci_event_le_meta_get_subevent_code(packet) != HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE) break;
            if (hci_subevent_le_connection_update_complete_get_status(packet) != ERROR_CODE_SUCCESS) break;
            set_report_interval_from_conn_interval(
                hci_subevent_le_connection_update_complete_get_conn_interval(packet));
            LOG("接続パラメータ更新: interval %" PRIu32 " ms\n", input_report_interval_ms);
            break;

        case HCI_EVENT_ENCRYPTION_CHANGE:
            LOG("暗号化変更: status 0x%02x, enabled %u\n",
                hci_event_encryption_change_get_status(packet),
                hci_event_encryption_change_get_encryption_enabled(packet));
            break;

        case HCI_EVENT_DISCONNECTION_COMPLETE: {
            uint8_t reason = hci_event_disconnection_complete_get_reason(packet);
            LOG("=== 切断: reason 0x%02x ===\n", reason);
            // MIC 失敗 = 保存している LTK が本体側と食い違っている。
            // そのまま再接続用で名乗り続けると毎回ここで落ちるので、
            // 古いボンドを捨てて発見用に戻し、本体に登録し直してもらう
            if (reason == ERROR_CODE_CONNECTION_TERMINATED_DUE_TO_MIC_FAILURE){
                LOG("  保存済みの LTK が古いため、ボンドを破棄して再ペアリングを待つ\n");
                forget_bond();
            }
            input_reports_stop();
            con_handle = HCI_CON_HANDLE_INVALID;
            response_pending = false;
            rumble_seen = false;
            feature_flags = 0;
            switch2_motion_reset(&motion_state);
            nfc_reset();
            wake_stop();
            // 登録が完了した相手にだけ再接続用で名乗る。
            // 未完のまま切り替えると本体が発見できなくなる
            set_advertisement_mode((registration_complete && bonded_console_valid)
                                   ? ADV_MODE_RECONNECT : ADV_MODE_DISCOVERY);
            gap_advertisements_enable(1);
            break;
        }

        default:
            break;
    }
}

// ATT サーバからの can-send-now 通知だけを処理する。
// packet_handler を両方に登録すると HCI イベントが二重に届き、
// 切断処理やアドバタイズ設定が 2 回走ってしまう
static void att_server_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t * packet,
                                      uint16_t size){
    UNUSED(channel);
    UNUSED(size);

    if (packet_type != HCI_EVENT_PACKET) return;
    if (hci_event_packet_get_type(packet) != ATT_EVENT_CAN_SEND_NOW) return;
    if (!response_pending) return;

    response_pending = false;
    att_server_notify(con_handle, 0x001e, response_buffer, response_len);
}

// SMP は使わない方式なので、本体が SMP を仕掛けてこないことの確認用
static void sm_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t * packet, uint16_t size){
    UNUSED(channel);
    UNUSED(size);

    if (packet_type != HCI_EVENT_PACKET) return;

    switch (hci_event_packet_get_type(packet)){
        case SM_EVENT_JUST_WORKS_REQUEST:
        case SM_EVENT_NUMERIC_COMPARISON_REQUEST:
        case SM_EVENT_PASSKEY_DISPLAY_NUMBER:
        case SM_EVENT_PAIRING_STARTED:
            LOG("本体が SMP ペアリングを開始した (event 0x%02x)。実機は SMP を使わないので想定外\n",
                hci_event_packet_get_type(packet));
            break;
        case SM_EVENT_PAIRING_COMPLETE:
            LOG("SMP ペアリング完了: status 0x%02x\n", sm_event_pairing_complete_get_status(packet));
            break;
        default:
            break;
    }
}

//----------------------------------------------------------
// 起動処理
//----------------------------------------------------------
int btstack_main(int argc, const char * argv[]);
int btstack_main(int argc, const char * argv[]){
    UNUSED(argc);
    UNUSED(argv);

#ifdef _WIN32
    // 本ファイルは UTF-8。既定の CP932 コンソールでは文字化けするので切り替える
    SetConsoleOutputCP(CP_UTF8);
#endif
    {
        const char * value = getenv("SWITCH2LIB_DEBUG");
        if ((value != NULL) && (value[0] != '0')) log_enabled = true;
    }

    // HCI パケットログは port 側 (main.c) が環境変数 BTSTACK_HCI_DUMP=1 で面倒を見る。
    // ここで別途開くと、書き込み可能な場所の解決を二重に持つことになるため行わない

    // BR/EDR は使わないので不可視にしておく
    gap_discoverable_control(0);
    gap_connectable_control(0);

    l2cap_init();
    sm_init();

    install_stick_calibration();
    build_gatt_db();
    att_server_init(att_db_util_get_address(), att_read_callback, att_write_callback);

    // アドバタイズ: 実機と同じデータ、30ms 間隔、無指向・接続可能
    // 無指向でも btstack は direct_address を無条件に参照するため NULL は渡せない
    gap_advertisements_set_params(0x0030, 0x0030, 0x00, 0, null_addr, 0x07, 0x00);
    gap_advertisements_set_data(sizeof(adv_data), adv_data);
    gap_advertisements_enable(1);

    hci_event_callback_registration.callback = &packet_handler;
    hci_add_event_handler(&hci_event_callback_registration);
    att_server_register_packet_handler(&att_server_packet_handler);

    sm_event_callback_registration.callback = &sm_packet_handler;
    sm_add_event_handler(&sm_event_callback_registration);

    // SMP を通さずに独自導出の LTK で暗号化できるようにする
    sm_register_ltk_callback(&get_ltk_callback);

    log_info("API switch2Lib started");
    hci_power_control(HCI_POWER_ON);

    return 0;
}
