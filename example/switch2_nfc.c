//==============================================================================================
/**
 * @file    switch2_nfc.c
 * @brief   Switch 2 の NFC (amiibo) コマンド 0x01 で使うペイロード生成
 *
 * ndeadly/switch2_controller_research の commands.md はサブコマンドの一覧までで、
 * ペイロードの中身までは載っていない。Dycool/NS-PC-Control の
 * server/src/s2_nfc_codec.cpp が実機キャプチャから組み立て方を明らかにしており、
 * 本ファイルはその NTAG215 (540 byte) 系の処理を C へ移植したもの。
 *
 * 新しい figure-v3 (NTAG I2C Plus 2K、2048 byte) には対応していない。
 */
//==============================================================================================

#include <string.h>

#include "switch2_nfc.h"

// 540 byte ダンプに NTAG の originality signature が含まれていないときの代替。
// Switch 1 のコントローラエミュレータが以前から使っている既知の値。
// 本来は個体ごとに違うので、572 byte ダンプがあればそちらが優先される
static const uint8_t fallback_signature[SWITCH2_NFC_SIGNATURE_SIZE] = {
    0x7D, 0xFD, 0xF0, 0x79, 0x36, 0x51, 0xAB, 0xD7,
    0x46, 0x6E, 0x39, 0xC1, 0x91, 0xBA, 0xBE, 0xB8,
    0x56, 0xCE, 0xED, 0xF1, 0xCE, 0x44, 0xCC, 0x75,
    0xEA, 0xFB, 0x27, 0x09, 0x4D, 0x08, 0x7A, 0xE8,
};

static void set_error(const char ** error, const char * value){
    if (error != NULL) *error = value;
}

static void write_u16le(uint8_t * dst, uint16_t value){
    dst[0] = (uint8_t)  (value & 0xffu);
    dst[1] = (uint8_t) ((value >> 8) & 0xffu);
}

// NTAG215 の 7 byte UID は page0 の [0..2] と page1 の [0..3] に分かれて入る
static void uid_from_raw(const uint8_t * raw, uint8_t * uid){
    uid[0] = raw[0]; uid[1] = raw[1]; uid[2] = raw[2];
    uid[3] = raw[4]; uid[4] = raw[5]; uid[5] = raw[6]; uid[6] = raw[7];
}

/**
 * ISO14443 のカスケード BCC を検算する。amiibo ダンプかどうかの最低限の判定
 */
static bool validate_raw_dump(const uint8_t * raw, const char ** error){
    uint8_t bcc0 = (uint8_t) (0x88u ^ raw[0] ^ raw[1] ^ raw[2]);
    uint8_t bcc1 = (uint8_t) (raw[4] ^ raw[5] ^ raw[6] ^ raw[7]);

    if ((raw[3] != bcc0) || (raw[8] != bcc1)){
        set_error(error, "UID/BCC が矛盾している。NTAG215 の生ダンプではない");
        return false;
    }
    return true;
}

bool switch2_nfc_load(switch2_nfc_tag_t * tag, const uint8_t * data, size_t len,
                      const char ** error){
    memset(tag, 0, sizeof(*tag));

    switch (len){
        case SWITCH2_NFC_EXTENDED_DUMP_SIZE:    // 572: 生ダンプ + 実物の署名
            memcpy(tag->raw, data, SWITCH2_NFC_RAW_DUMP_SIZE);
            memcpy(tag->signature, &data[SWITCH2_NFC_RAW_DUMP_SIZE], SWITCH2_NFC_SIGNATURE_SIZE);
            tag->signature_from_file = true;
            break;
        case SWITCH2_NFC_RAW_DUMP_SIZE:         // 540: 生ダンプ
            memcpy(tag->raw, data, SWITCH2_NFC_RAW_DUMP_SIZE);
            memcpy(tag->signature, fallback_signature, SWITCH2_NFC_SIGNATURE_SIZE);
            break;
        case SWITCH2_NFC_TAGMO_DUMP_SIZE:       // 532: TagMo 形式。末尾は 0 のまま
            memcpy(tag->raw, data, SWITCH2_NFC_TAGMO_DUMP_SIZE);
            memcpy(tag->signature, fallback_signature, SWITCH2_NFC_SIGNATURE_SIZE);
            break;
        default:
            set_error(error, "amiibo ダンプは 532 / 540 / 572 byte のいずれかである必要がある");
            return false;
    }

    if (!validate_raw_dump(tag->raw, error)) return false;

    uid_from_raw(tag->raw, tag->uid);
    tag->loaded = true;
    return true;
}

void switch2_nfc_clear(switch2_nfc_tag_t * tag){
    memset(tag, 0, sizeof(*tag));
}

void switch2_nfc_build_status(const switch2_nfc_tag_t * tag, bool tag_present,
                              uint8_t status, uint8_t detail, uint8_t * out){
    memset(out, 0, SWITCH2_NFC_STATUS_PAYLOAD_SIZE);

    if (!tag_present || !tag->loaded){
        // タグなし。実機はここで 0x07 / 0x41 を返す
        out[0] = 0x07;
        out[1] = 0x41;
        return;
    }
    out[0] = status;
    out[1] = detail;
    out[4] = 0x01;
    out[5] = 0x01;
    out[6] = 0x02;
    out[8] = SWITCH2_NFC_UID_SIZE;
    memcpy(&out[9], tag->uid, SWITCH2_NFC_UID_SIZE);
}

bool switch2_nfc_build_read_payload(const switch2_nfc_tag_t * tag,
                                    const uint8_t * metadata, bool write_mode,
                                    uint8_t * out){
    if (!tag->loaded) return false;

    memset(out, 0, SWITCH2_NFC_READ_PAYLOAD_SIZE);
    out[0] = 0x01;
    write_u16le(&out[1], write_mode ? 0x0040 : 0x0258);
    out[3] = 0x04;
    out[7] = 0x01;
    out[8] = 0x02;
    out[9] = 0x00;

    out[10] = SWITCH2_NFC_UID_SIZE;
    memcpy(&out[11], tag->uid, SWITCH2_NFC_UID_SIZE);
    memcpy(&out[22], tag->signature, SWITCH2_NFC_SIGNATURE_SIZE);

    // byte 54..62 は直前の 0x06 要求の byte 10..18 をそのまま返す。
    // 読み出しベクタ (03 00 3B 3C 77 78 86 00 00) と書き込みベクタ
    // (01 03 03 00 00 00 00 00 00) のどちらでも、決め打ちせずに済む
    memcpy(&out[54], metadata, SWITCH2_NFC_OPERATION_META_SIZE);

    if (write_mode){
        // 書き込み準備のときは NTAG page3 (capability container) の 4 byte だけ返す
        memcpy(&out[SWITCH2_NFC_READ_METADATA_SIZE], &tag->raw[12], 4);
    } else {
        memcpy(&out[SWITCH2_NFC_READ_METADATA_SIZE], tag->raw, SWITCH2_NFC_RAW_DUMP_SIZE);
    }
    return true;
}

bool switch2_nfc_build_chunk(const uint8_t * buffer, size_t buffer_len, uint16_t offset,
                             uint8_t * out, size_t * out_len){
    size_t length;

    *out_len = 0;
    if ((buffer_len == 0) || (offset >= buffer_len)) return false;

    length = buffer_len - offset;
    if (length > SWITCH2_NFC_CHUNK_DATA_SIZE) length = SWITCH2_NFC_CHUNK_DATA_SIZE;

    out[0] = ((offset + length) == buffer_len) ? 1u : 0u;
    write_u16le(&out[1], (uint16_t) length);
    memcpy(&out[SWITCH2_NFC_CHUNK_HEADER_SIZE], &buffer[offset], length);
    *out_len = SWITCH2_NFC_CHUNK_HEADER_SIZE + length;
    return true;
}

bool switch2_nfc_apply_write(switch2_nfc_tag_t * tag, const uint8_t * staging,
                             const char ** error){
    uint8_t candidate[SWITCH2_NFC_RAW_DUMP_SIZE];
    size_t  record_count;
    size_t  cursor;
    size_t  record;

    if (!tag->loaded){
        set_error(error, "タグが選択されていない");
        return false;
    }
    if ((staging[0] != 0xD0) || (staging[1] != 0x07)){
        set_error(error, "書き込みステージングのヘッダが D0 07 ではない");
        return false;
    }
    if (memcmp(&staging[2], tag->uid, SWITCH2_NFC_UID_SIZE) != 0){
        set_error(error, "書き込みステージングの UID が選択中の amiibo と違う");
        return false;
    }

    record_count = staging[21];
    if ((record_count == 0) || (record_count > 16)){
        set_error(error, "書き込みレコード数が不正");
        return false;
    }

    memcpy(candidate, tag->raw, sizeof(candidate));

    cursor = 22;
    for (record = 0; record < record_count; record++){
        uint8_t page;
        size_t  length;
        size_t  address;

        if ((cursor + 2) > SWITCH2_NFC_WRITE_STAGING_SIZE){
            set_error(error, "書き込みレコードのヘッダが途中で切れている");
            return false;
        }
        page   = staging[cursor++];
        length = staging[cursor++];
        if ((page == 0) || (length == 0) || ((cursor + length) > SWITCH2_NFC_WRITE_STAGING_SIZE)){
            set_error(error, "書き込みレコードが不正または途中で切れている");
            return false;
        }
        address = (size_t) page * 4u;
        // 実機の書き込みは page5 から page129 の末尾までに限られる。
        // UID / 製造者ページと NTAG の設定ページは対象外
        if ((address < 20) || ((address + length) > 520)){
            set_error(error, "書き込みレコードが保護領域または範囲外を指している");
            return false;
        }
        memcpy(&candidate[address], &staging[cursor], length);
        cursor += length;
    }

    for (; cursor < SWITCH2_NFC_WRITE_STAGING_SIZE; cursor++){
        if (staging[cursor] != 0){
            set_error(error, "書き込みレコードの後ろに 0 以外が残っている");
            return false;
        }
    }

    // byte 13..16 は物理タグとのやり取り中だけ使う一時ロック。
    // 保存する像には全レコード適用後の最終ロック (17..20) を入れる
    memcpy(&candidate[16], &staging[17], 4);
    memcpy(tag->raw, candidate, sizeof(candidate));
    tag->modified = true;
    return true;
}
