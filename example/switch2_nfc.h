//==============================================================================================
/**
 * @file    switch2_nfc.h
 * @brief   Switch 2 の NFC (amiibo) コマンド 0x01 で使うペイロード生成
 *
 * NTAG215 の生ダンプを、本体が要求する形式へ組み立てる部分だけを切り出したもの。
 * 状態遷移 (スキャン開始/読み取り/取り外し) は switch2Lib.c 側が持つ。
 */
//==============================================================================================

#ifndef SWITCH2_NFC_H
#define SWITCH2_NFC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined __cplusplus
extern "C" {
#endif

#define SWITCH2_NFC_RAW_DUMP_SIZE       540
#define SWITCH2_NFC_TAGMO_DUMP_SIZE     532
#define SWITCH2_NFC_SIGNATURE_SIZE      32
#define SWITCH2_NFC_EXTENDED_DUMP_SIZE  (SWITCH2_NFC_RAW_DUMP_SIZE + SWITCH2_NFC_SIGNATURE_SIZE)
#define SWITCH2_NFC_UID_SIZE            7

#define SWITCH2_NFC_STATUS_PAYLOAD_SIZE 61
#define SWITCH2_NFC_READ_METADATA_SIZE  63
#define SWITCH2_NFC_READ_TRAILER_SIZE   19
#define SWITCH2_NFC_READ_PAYLOAD_SIZE   (SWITCH2_NFC_READ_METADATA_SIZE \
                                         + SWITCH2_NFC_RAW_DUMP_SIZE \
                                         + SWITCH2_NFC_READ_TRAILER_SIZE)   // 622
#define SWITCH2_NFC_OPERATION_META_SIZE 9
#define SWITCH2_NFC_WRITE_STAGING_SIZE  454

// 本体は 622 byte のバッファを offset 指定で 70 byte ずつ取りに来る。
// Bluetooth の ATT MTU (512) には一度に載らないため必ず分割される
#define SWITCH2_NFC_CHUNK_DATA_SIZE     70
#define SWITCH2_NFC_CHUNK_HEADER_SIZE   3
#define SWITCH2_NFC_CHUNK_PAYLOAD_SIZE  (SWITCH2_NFC_CHUNK_HEADER_SIZE + SWITCH2_NFC_CHUNK_DATA_SIZE)

typedef struct {
    uint8_t raw[SWITCH2_NFC_RAW_DUMP_SIZE];
    uint8_t signature[SWITCH2_NFC_SIGNATURE_SIZE];
    uint8_t uid[SWITCH2_NFC_UID_SIZE];
    bool    loaded;
    bool    signature_from_file;   // 572 byte ダンプなら実物の署名が入っている
    bool    modified;              // ゲームが書き戻した
} switch2_nfc_tag_t;

/**
 * @brief ダンプを取り込む
 * @param data  532 / 540 / 572 byte のいずれか
 * @param error 失敗理由 (静的文字列)。不要なら NULL
 * @note  572 byte の場合は末尾 32 byte を NTAG の originality signature として使う。
 *        それ以外は既知の代替署名で埋める (Switch 1 のエミュレータ各種と同じもの)
 */
bool switch2_nfc_load(switch2_nfc_tag_t * tag, const uint8_t * data, size_t len,
                      const char ** error);

void switch2_nfc_clear(switch2_nfc_tag_t * tag);

/**
 * @brief サブコマンド 0x05 (状態取得) の 61 byte ペイロードを組み立てる
 */
void switch2_nfc_build_status(const switch2_nfc_tag_t * tag, bool tag_present,
                              uint8_t status, uint8_t detail, uint8_t * out);

/**
 * @brief サブコマンド 0x15 で本体が読み出す 622 byte バッファを組み立てる
 * @param metadata   直前の 0x06 要求の byte 10..18 をそのまま echo する 9 byte
 * @param write_mode 書き込み準備なら true (ダンプ本体の代わりに page3 の 4 byte だけ返す)
 */
bool switch2_nfc_build_read_payload(const switch2_nfc_tag_t * tag,
                                    const uint8_t * metadata, bool write_mode,
                                    uint8_t * out);

/**
 * @brief 622 byte バッファの一部を、本体が期待するチャンク形式で切り出す
 *        [0] = 最終チャンクなら 1 / [1..2] = 長さ (LE16) / [3..] = データ
 */
bool switch2_nfc_build_chunk(const uint8_t * buffer, size_t buffer_len, uint16_t offset,
                             uint8_t * out, size_t * out_len);

/**
 * @brief サブコマンド 0x14 で送られてくる 454 byte のステージング像を反映する
 * @note  ゲームが amiibo へ書き戻すときに使う。UID とロックバイトは保護される
 */
bool switch2_nfc_apply_write(switch2_nfc_tag_t * tag, const uint8_t * staging,
                             const char ** error);

#if defined __cplusplus
}
#endif

#endif // SWITCH2_NFC_H
