//==============================================================================================
/**
 * @file    switch2Lib.h
 * @brief   switch2Lib (Switch 2 Pro Controller エミュレータ) が公開する API
 *
 * btkeyLib (Switch 1 Pro Controller / Bluetooth Classic HID) と同じ関数シグネチャを
 * 提供する。ホストアプリケーションは DLL を差し替えるだけで Switch 2 を操作できる。
 *
 * 実装は switch2Lib.c、run loop の起動/停止は
 * port/{windows-winusb,libusb}/main.c の start_gamepad()/shutdown_gamepad()。
 *
 * プロトコル情報の出典:
 *   https://github.com/ndeadly/switch2_controller_research
 */
//==============================================================================================

#ifndef SWITCH2LIB_H
#define SWITCH2LIB_H

#include <stdbool.h>
#include <stdint.h>

#ifdef _WIN32
#define SWITCH2LIB_API __declspec(dllexport)
#else
#define SWITCH2LIB_API __attribute__((visibility("default")))
#endif

#if defined __cplusplus
extern "C" {
#endif

//----------------------------------------------------------
// send_button() に渡すビット定義
//
// bit 0-23 は btkeyLib (Switch 1) と同じ割り当て。Switch 2 の入力レポート 0x09 は
// ビット配置が全く違うため、ライブラリ内部で読み替えている。
// 既存のホストコードをそのまま使えるようにするための互換レイヤ。
//
// Switch 1 にしか無いボタン (SL/SR、充電グリップ) は Switch 2 Pro Controller に
// 存在しないため無視される。逆に Switch 2 で追加された C / GL / GR は
// bit 24 以降に割り当てた。
//----------------------------------------------------------
#define SWITCH2_BTN_Y              (1u << 0)
#define SWITCH2_BTN_X              (1u << 1)
#define SWITCH2_BTN_B              (1u << 2)
#define SWITCH2_BTN_A              (1u << 3)
#define SWITCH2_BTN_SR_RIGHT       (1u << 4)   // Switch 2 Pro には無い
#define SWITCH2_BTN_SL_RIGHT       (1u << 5)   // Switch 2 Pro には無い
#define SWITCH2_BTN_R              (1u << 6)
#define SWITCH2_BTN_ZR             (1u << 7)

#define SWITCH2_BTN_MINUS          (1u << 8)
#define SWITCH2_BTN_PLUS           (1u << 9)
#define SWITCH2_BTN_STICK_R        (1u << 10)
#define SWITCH2_BTN_STICK_L        (1u << 11)
#define SWITCH2_BTN_HOME           (1u << 12)
#define SWITCH2_BTN_CAPTURE        (1u << 13)
#define SWITCH2_BTN_CHARGING_GRIP  (1u << 15)  // Switch 2 Pro には無い

#define SWITCH2_BTN_DOWN           (1u << 16)
#define SWITCH2_BTN_UP             (1u << 17)
#define SWITCH2_BTN_RIGHT          (1u << 18)
#define SWITCH2_BTN_LEFT           (1u << 19)
#define SWITCH2_BTN_SR_LEFT        (1u << 20)  // Switch 2 Pro には無い
#define SWITCH2_BTN_SL_LEFT        (1u << 21)  // Switch 2 Pro には無い
#define SWITCH2_BTN_L              (1u << 22)
#define SWITCH2_BTN_ZL             (1u << 23)

// Switch 2 で追加されたボタン (btkeyLib には存在しない)
#define SWITCH2_BTN_C              (1u << 24)  // C ボタン (ゲームチャット)
#define SWITCH2_BTN_GL             (1u << 25)  // 背面 GL
#define SWITCH2_BTN_GR             (1u << 26)  // 背面 GR

// スティックの中立値。send_stick_l() / send_stick_r() は 0-4095 を取る
#define SWITCH2_STICK_CENTER       2048

//----------------------------------------------------------
// btkeyLib 互換 API
//----------------------------------------------------------

/**
 * @brief Switch 2 本体に接続済みかを返す
 * @note  LE 接続が確立し、本体が入力レポート (handle 0x000e) を購読した時点で
 *        true になる。切断されると false に戻る。
 */
bool SWITCH2LIB_API gamepad_paired(void);

/**
 * @brief ボタン押下状態を設定する
 * @param button_status SWITCH2_BTN_* のビットマスク
 * @param press_time    未使用 (btkeyLib との ABI 互換のため残置)
 */
void SWITCH2LIB_API send_button(uint32_t button_status, uint32_t press_time);

/**
 * @brief 右スティックの状態を設定する
 * @param stick_horizontal 水平方向 (0-4095、中立 2048)
 * @param stick_vertical   垂直方向 (0-4095、中立 2048)
 * @param press_time       未使用 (btkeyLib との ABI 互換のため残置)
 */
void SWITCH2LIB_API send_stick_r(uint32_t stick_horizontal, uint32_t stick_vertical, uint32_t press_time);

/**
 * @brief 左スティックの状態を設定する
 * @param stick_horizontal 水平方向 (0-4095、中立 2048)
 * @param stick_vertical   垂直方向 (0-4095、中立 2048)
 * @param press_time       未使用 (btkeyLib との ABI 互換のため残置)
 */
void SWITCH2LIB_API send_stick_l(uint32_t stick_horizontal, uint32_t stick_vertical, uint32_t press_time);

/**
 * @brief ジャイロの状態を設定する
 * @param gyro1/2/3 X/Y/Z 軸の角速度。btkeyLib と同じ単位 (16.384 count = 1 dps)
 * @note  本体がモーションを要求している間だけ入力レポートに載る。Switch 2 は
 *        6 軸の生値ではなく姿勢クォータニオンを送る形式なので、ライブラリ内部で
 *        角速度を積分して姿勢に変換している。
 */
void SWITCH2LIB_API send_gyro(int16_t gyro1, int16_t gyro2, int16_t gyro3);

/**
 * @brief 加速度センサの状態を設定する
 * @param accel_x/y/z btkeyLib と同じ単位 (4096 count = 1g)
 * @note  座標系も btkeyLib と同じ Switch 1 Pro Controller 基準 (X 前, Y 左, Z 上)。
 *        既定値は「机に置いた状態」= (0, 0, 4096)。
 */
void SWITCH2LIB_API send_accel(int16_t accel_x, int16_t accel_y, int16_t accel_z);

/**
 * @brief コントローラのカラーを設定する
 * @param pad_color       本体色
 * @param button_color    ボタン色
 * @param leftgrip_color  ハイライト色 (Switch 2 では「左グリップ」ではない)
 * @param rightgrip_color グリップ色
 * @note  各色のバイト順は btkeyLib と同一 (下位バイトから順に格納)。
 *        本体はフラッシュ 0x013019 以降を読んで表示するため、接続前に呼ぶこと。
 */
void SWITCH2LIB_API send_padcolor(uint32_t pad_color, uint32_t button_color, uint32_t leftgrip_color,
                                  uint32_t rightgrip_color);

/**
 * @brief amiibo ダンプファイルを読み込み、タグをかざした状態にする
 * @param path 532 / 540 / 572 byte の NTAG215 ダンプ。NULL を渡すと取り外す
 * @note  572 byte のダンプには NTAG の originality signature が含まれるので、
 *        あればそちらを使う。無い場合は既知の代替値で埋める。
 *        ゲームからの書き戻しはメモリ上のダンプに反映されるが、
 *        ファイルへは保存されない (switch2_amiibo_modified() で確認できる)。
 * @note  新しい figure-v3 (NTAG I2C Plus 2K、2048 byte) には未対応。
 */
void SWITCH2LIB_API send_amiibo(const char * path);

/**
 * @brief 直前に受信した振動データが「振動あり」かどうかを返す
 * @note  Switch 2 は振動の変化時にしか出力レポートを送ってこないため、
 *        最後の振動データ受信から一定時間が経つと自動で false に戻る。
 */
bool SWITCH2LIB_API get_rumble(void);

/**
 * @brief 振動受信時に自動で押下扱いにするボタンのビットマスクを設定する
 */
void SWITCH2LIB_API rumble_register(uint32_t key);

//----------------------------------------------------------
// Switch 2 固有 API
//----------------------------------------------------------

/**
 * @brief スリープ中の Switch 2 本体を起こす
 *
 * 実機コントローラーが HOME ボタンで本体を復帰させるときと同じ、種別 0x81 の
 * アドバタイズを本体アドレス付きで送出する。本体が応答して接続してくるか、
 * 一定時間が過ぎると通常の再接続用アドバタイズに戻る。
 *
 * @return ペアリング済みの本体が無い、または既に接続済みの場合は false
 * @note   別スレッドから呼んでも安全 (btstack の run loop へ処理を委譲する)。
 */
bool SWITCH2LIB_API wake_console(void);

/**
 * @brief ペアリング済みの本体があるかを返す
 */
bool SWITCH2LIB_API console_bonded(void);

/**
 * @brief デバッグログの出力を切り替える (既定は無効)
 * @note  環境変数 SWITCH2LIB_DEBUG=1 でも有効にできる。これはコンソールへの
 *        文字出力のみ。HCI パケットログが要る場合は BTSTACK_HCI_DUMP=1 を指定する
 *        (%LOCALAPPDATA%\btstack\hci_dump.pklg に出力される)。
 */
void SWITCH2LIB_API switch2_set_debug(bool enabled);

/**
 * @brief モーション (ジャイロ/加速度) の送信に対応しているかを返す
 */
bool SWITCH2LIB_API switch2_motion_supported(void);

/**
 * @brief amiibo の提示に対応しているかを返す
 */
bool SWITCH2LIB_API switch2_amiibo_supported(void);

/**
 * @brief 読み込み中の amiibo がゲームによって書き換えられたかを返す
 * @note  書き戻しはメモリ上のダンプにしか反映されない。保存したい場合は
 *        switch2_amiibo_save() でファイルへ書き出すこと
 */
bool SWITCH2LIB_API switch2_amiibo_modified(void);

/**
 * @brief 現在のダンプ (書き戻し済み) を 540 byte のファイルへ保存する
 * @return タグが無い、または書き出しに失敗した場合は false
 */
bool SWITCH2LIB_API switch2_amiibo_save(const char * path);

#if defined __cplusplus
}
#endif

#endif // SWITCH2LIB_H
