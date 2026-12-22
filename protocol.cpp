// 制御部プロトコルの組み立て・分解・表示
// パケット形式は protocol.h を参照

#include "protocol.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <sstream>

// 値を上位バイトから格納する。負数は2の補数になる。
void storeUint(uint8_t* buf, std::size_t size, int64_t value) {
    const uint64_t bits = static_cast<uint64_t>(value);  // 負数もビット列として扱う
    for (std::size_t i = 0; i < size; ++i) {
        const std::size_t shift = (size - 1 - i) * 8;  // 先頭が最上位バイト
        buf[i] = static_cast<uint8_t>((bits >> shift) & 0xFF);
    }
}

// 受信バイト列を上位バイトから数値にする。unsigned_value=false のとき先頭バイトを符号付きにする。
int64_t getDataFromSerial(const uint8_t* data, std::size_t length, bool unsigned_value) {
    if (data == nullptr || length == 0) {
        return 0;  // 空データは 0
    }
    int64_t value = 0;
    for (std::size_t i = 0; i < length; ++i) {
        value <<= 8;  // 次のバイトを下位へつなぐ
        int byte = data[i];
        if (i == 0 && !unsigned_value && byte >= 0x80) {
            byte -= 0x100;  // 先頭バイトの最上位ビットを符号として扱う
        }
        value += byte;
    }
    return value;
}

// ヘッダ、版数、識別子、データ長を格納する。
void setHeaderCode(SendData& send_data, uint8_t identifier, uint8_t length) {
    send_data.head[0] = 0x00;  // ヘッダ 1 バイト目
    send_data.head[1] = 0xFF;  // ヘッダ 2 バイト目
    send_data.head[2] = 0xFF;  // ヘッダ 3 バイト目
    send_data.head[3] = 0xFF;  // ヘッダ 4 バイト目
    send_data.version = kCmdVersion;
    send_data.identifier = identifier;
    if (kCmdVersion0x12) {
        send_data.len = length;  // 版数 0x12 は実バイト数
    } else {
        send_data.len = static_cast<uint8_t>((length << 1) & 0xFF);  // 旧版は長さを 2 倍して格納
    }
}

// 0xFF の直後に 0x00 を足し、チェックサムを書いて送信バイト数を返す。
int calcCheckCode(SendData& send_data) {
    const int length = kCmdVersion0x12 ? send_data.len : (send_data.len >> 1);  // スタッフィング前の長さ

    // データ中の 0xFF を 0xFF 00 に置き換え、ヘッダと区別する
    std::vector<uint8_t> stuffed;
    stuffed.reserve(static_cast<std::size_t>(length) * 2);
    for (int i = 0; i < length; ++i) {
        const uint8_t value = send_data.data[i];
        stuffed.push_back(value);
        if (value == 0xFF) {
            stuffed.push_back(0x00);  // 0xFF の直後に 0x00 を足す
        }
    }
    const int num = static_cast<int>(stuffed.size());  // スタッフィング後の長さ

    int checksum_count = 0;  // チェックサム対象のバイト数
    int checksum_index = 0;  // チェックサムを書く位置
    if (kCmdVersion0x12) {
        send_data.len = static_cast<uint8_t>(num & 0xFF);
        checksum_count = num + 3;  // 版数・識別子・長さ・データ
        checksum_index = num + 7;  // ヘッダ4 + 版数 + 識別子 + 長さ + データ
    } else {
        send_data.len = static_cast<uint8_t>((num << 1) & 0xFF);
        checksum_count = num + 4;
        checksum_index = num + 8;
    }

    // スタッフィング後のデータを data に戻す
    const int copy_len = std::min(num, static_cast<int>(kCmdDataSize));
    for (int i = 0; i < copy_len; ++i) {
        send_data.data[i] = stuffed[static_cast<std::size_t>(i)];
    }

    // 版数からデータ末尾までの合計の下位 1 バイトをチェックサムにする
    auto* raw = reinterpret_cast<uint8_t*>(&send_data);
    const int version_offset = static_cast<int>(offsetof(SendData, version));
    uint8_t total = 0;
    for (int i = 0; i < checksum_count; ++i) {
        total = static_cast<uint8_t>(total + raw[version_offset + i]);
    }
    raw[checksum_index] = total;
    return num + 8;  // ヘッダ4 + 版数 + 識別子 + 長さ + データ + チェックサム
}

// SendData の先頭から packet_len バイトを取り出す
std::vector<uint8_t> packetBytes(const SendData& send_data, int packet_len) {
    const auto* raw = reinterpret_cast<const uint8_t*>(&send_data);
    return std::vector<uint8_t>(raw, raw + packet_len);
}

// 受信バッファから1パケット取り出す。足りなければ false。揃った分は buf から消す。
bool takePacket(std::vector<uint8_t>& buf, Packet& packet) {
    const uint8_t header[4] = {0x00, 0xFF, 0xFF, 0xFF};  // パケット開始の目印

    while (true) {
        // ヘッダを探す。見つからなければ末尾 3 バイトだけ残して捨てる
        auto it = std::search(buf.begin(), buf.end(), std::begin(header), std::end(header));
        if (it == buf.end()) {
            if (buf.size() > 3) {
                buf.erase(buf.begin(), buf.end() - 3);  // 途中のヘッダ候補を残す
            }
            return false;
        }
        if (it != buf.begin()) {
            buf.erase(buf.begin(), it);  // ヘッダより前のゴミを捨てる
        }
        if (buf.size() < 7) {
            return false;  // ヘッダ・版数・識別子・長さが揃っていない
        }

        int num = 0;              // データ長
        int packet_size = 0;      // パケット全体のバイト数
        int checksum_count = 0;   // チェックサム対象のバイト数
        int checksum_index = 0;   // チェックサムの位置
        if (kCmdVersion0x12) {
            num = buf[6];
            packet_size = num + 8;
            checksum_count = num + 3;
            checksum_index = num + 7;
        } else {
            num = buf[6] >> 1;  // 旧版は長さが 2 倍で入っている
            packet_size = num + 9;
            checksum_count = num + 4;
            checksum_index = num + 8;
        }
        if (static_cast<int>(buf.size()) < packet_size) {
            return false;  // まだ1パケット分そろっていない
        }

        // 版数からデータ末尾までの合計と、受信したチェックサムを比べる
        uint8_t total = 0;
        for (int i = 0; i < checksum_count; ++i) {
            total = static_cast<uint8_t>(total + buf[4 + i]);
        }
        if (total != buf[static_cast<std::size_t>(checksum_index)]) {
            buf.erase(buf.begin());  // 先頭1バイトを捨てて次のヘッダを探す
            continue;
        }

        // 0xFF 00 を 0xFF に戻してデータ部を取り出す
        std::vector<uint8_t> payload;
        payload.reserve(static_cast<std::size_t>(num));
        int i = 0;
        while (i < num) {
            payload.push_back(buf[7 + i]);
            if (buf[7 + i] == 0xFF && i + 1 < num && buf[7 + i + 1] == 0x00) {
                i += 2;  // スタッフィングの 0x00 を読み飛ばす
            } else {
                i += 1;
            }
        }

        packet.identifier = buf[5];
        packet.payload = std::move(payload);
        buf.erase(buf.begin(), buf.begin() + packet_size);  // 取り出した分をバッファから消す
        return true;
    }
}

// バイト列を空白区切りの 16 進文字列にする
std::string toHex(const uint8_t* data, std::size_t length) {
    std::ostringstream oss;
    char tmp[4];
    for (std::size_t i = 0; i < length; ++i) {
        if (i > 0) {
            oss << ' ';
        }
        std::snprintf(tmp, sizeof(tmp), "%02X", data[i]);
        oss << tmp;
    }
    return oss.str();
}

namespace {

// 受信値を scale で割って実数にする
double scaled(const uint8_t* data, std::size_t length, double scale, bool unsigned_value = true) {
    return static_cast<double>(getDataFromSerial(data, length, unsigned_value)) / scale;
}

}  // namespace

// [0x20] の深度・回転・トルクなどを単位付きで表示する
std::string formatCmd20(const Cmd20& cmd) {
    std::ostringstream oss;
    oss << "[0x20] 深度=" << scaled(cmd.kusakushindo, 3, 1000.0, false) << " m"
        << " 実深度=" << scaled(cmd.depthReal, 3, 1000.0, false) << " m"
        << " 掘削速度=" << scaled(cmd.kusakuspeed, 3, 1000.0) << " m/分"
        << " 回転=" << scaled(cmd.kaitenspeed, 2, 100.0) << " rpm"
        << " トルク=" << scaled(cmd.toruku, 3, 1000.0) << " kN・m"
        << " 圧入力=" << scaled(cmd.atsuinput, 3, 1000.0) << " kN"
        << " 傾斜前後=" << scaled(cmd.keisyakeizengo, 2, 10.0, false) << " 度"
        << " 傾斜左右=" << scaled(cmd.keisyakeisayu, 2, 10.0, false) << " 度"
        << " 非常停止=" << static_cast<int>(cmd.EmergencyStop);
    return oss.str();
}

// [0x28] のメンテナンス計測値を表示する
std::string formatCmd28(const Cmd28& cmd) {
    std::ostringstream oss;
    oss << "[0x28] 深度=" << scaled(cmd.kusakushindo, 3, 1000.0, false) << " m"
        << " 実深度=" << scaled(cmd.depthReal, 3, 1000.0, false) << " m"
        << " トルクAD=" << getDataFromSerial(cmd.torqueAD, 2)
        << " 圧入力AD=" << getDataFromSerial(cmd.pressureAD, 2)
        << " 主深度パルス=" << getDataFromSerial(cmd.mainPulse, 4);
    return oss.str();
}

// [0xA0] パラメータ変更(1)の初期値を入れる
void fillCmdA0(CmdA0& cmd, const ParamA0& data) {
    std::memset(&cmd, 0, sizeof(cmd));  // 未設定項目は 0
    cmd.WorkSyu = static_cast<uint8_t>(data.work_syu);           // 作業種
    cmd.CompSyu = static_cast<uint8_t>(data.pressure_kind);      // 圧入力種別
    cmd.Flow = 1;                                               // 流量あり
    cmd.Slant = 1;                                              // 傾斜計あり
    cmd.SpeedCtrl = 0;                                          // 定速制御なし
    cmd.DepthSupple = 0;                                        // 補深度なし
    cmd.DepthSub = 0;                                           // 副深度なし
    cmd.AltitudeLevSyu = 0;                                     // 高さレベルなし
    cmd.Circle = 0;                                             // 旋回なし
    cmd.IndexSyu = 0;                                           // 指標値種類 指標１
    cmd.PrRpm = 1;                                              // PR回転数
    storeUint(cmd.DepthGoal, 10);                               // 目標深度
    storeUint(cmd.FlowGoal, 1000);                              // 目標流量
    cmd.EverySet = 0;                                           // ｍ毎設定なし
    cmd.EmptyDig = 1;                                           // 空堀あり
    cmd.Wing = 1;                                               // 羽切りあり
    cmd.PrickSyu = 0;                                           // 貫入値種類 貫入値１
    cmd.KugiriSyuM = 0;                                         // ｍ毎区切り 地上
    cmd.FlowEmptyAdd = static_cast<uint8_t>(data.kara_flow);    // 空堀区間流量
    cmd.RpmEmptyAdd = static_cast<uint8_t>(data.kara_rote);     // 空堀区間の回転
    cmd.DepthSencer = 0;                                        // 主深度センサー エンコーダー
    cmd.DirectDetect = 0;                                       // 回転方向検出なし
    cmd.TorqueSencer = static_cast<uint8_t>(data.torque_sencer); // トルクセンサー
    cmd.Warning[0] = 8;                                         // 警報出力選択１
    cmd.Warning[1] = 2;                                         // 警報出力選択２
    cmd.Warning[2] = 3;                                         // 警報出力選択３
    cmd.Warning[3] = 4;                                         // 警報出力選択４
    cmd.RpmSyu = 0;                                             // 回転種類なし
    cmd.MesStartZero = 0;                                       // 計測開始時０クリアなし
    cmd.OgaChaku = 0;                                           // オーガチャック開 有り
    cmd.RevCtrl = 0;                                            // 定回転制御なし
    cmd.FlowCtrl = 0;                                           // 定流量制御なし
    cmd.FullAuto = 0;                                           // フルオート ノーマル
    cmd.TorqueOverStop = 0;                                     // トルク圧超過で停止しない
    cmd.CompOverStop = 0;                                       // 圧入力超過で停止しない
    cmd.FlowInput = 0;                                          // 流量入力 ダイレクト
    cmd.DepthValueF = 0;                                        // 深度の値 通常
    cmd.FlowCheck = 0;                                          // 流量確認なし
    cmd.rpmInSelect = 0;                                        // 回転方向入力選択
    cmd.rpmhoukou = 0;                                          // 回転方向
    cmd.compsencerKind = static_cast<uint8_t>(data.pressure_sencer);  // 圧入力センサー種類
    cmd.pgachakuKind = 0;                                       // オーガチャック開の入力種類
    cmd.supDEpthSencer = 0;                                     // 補深度センサー エンコーダ
    cmd.kajyuSencer = 0;                                        // 荷重センサーなし
    cmd.kamaki = 0;                                             // 過巻 ON
    cmd.winchSencer = 0;                                        // ウィンチセンサーなし
    cmd.winchMode = 0;                                          // ウィンチモード 正
    cmd.flow2 = 0;                                              // 流量２なし
    cmd.DAselect[0] = 1;                                        // D/A１選択
    cmd.DAselect[1] = 2;                                        // D/A２選択
    cmd.DAselect[2] = 3;                                        // D/A３選択
    cmd.DAselect[3] = 4;                                        // D/A４選択
    cmd.DAselect[4] = 0;                                        // D/A５選択なし
    cmd.DAselect[5] = 0;                                        // D/A６選択なし
    storeUint(cmd.Filler, 0);                                   // 予備
    cmd.readHight = 0;                                          // リーダー高さなし
    cmd.stepCtrl = 0;                                           // ステップ制御なし
    cmd.fAutoDrive = 0;                                         // 自動運転なし
    cmd.depthcontrol = 0;                                       // 深度制御なし
    cmd.body_float = 0;                                         // 車体浮き検出なし
    cmd.AugerChuckPressure = 0;                                 // オーガチャック圧なし
    cmd.fUPS = 0;                                               // UPSなし
    cmd.settingTorque = 0;                                      // 設定トルク
    cmd.presPowerSel1 = 0;                                      // 圧力１選択なし
    cmd.presPowerSel2 = 0;                                      // 圧力２選択なし
    cmd.thermometer = 0;                                        // 温度計なし
    cmd.totalFlowSpeed = 0;                                     // 流速平均なし
    cmd.N_WirelessDpeht = 0;                                    // N無線 主深度なし
    cmd.BoomOga = 0;                                            // ブーム油圧なし
    cmd.RoteConV = 0;                                           // 回転制御電圧なし
    cmd.mjs = 0;                                                // mjs工法なし
    cmd.fDepthMedian = 0;                                       // 深度中央値化なし
    cmd.DepthMedianValue = 0;                                   // 深度中央値個数
}

// [0xA1] パラメータ変更(2)の初期値を入れる。係数は 1/100 や 1/1000 に換算する
void fillCmdA1(CmdA1& cmd, const ParamA1& data) {
    std::memset(&cmd, 0, sizeof(cmd));  // 未設定項目は 0
    storeUint(cmd.DepthParan, 1000);     // 主深度係数
    storeUint(cmd.SupDepthParam, 5000);  // 補深度係数
    storeUint(cmd.DupDepthParan, 5000);  // 副深度係数
    storeUint(cmd.RevParam, static_cast<int64_t>(data.rotation_coefficient * 100));          // 回転係数 1/100
    storeUint(cmd.TorqueParam, static_cast<int64_t>(data.torque_coefficient * 1000));        // トルク係数 1/1000
    storeUint(cmd.TorqueMask, static_cast<int64_t>(data.torque_mask * 1000));                // トルクマスク 1/1000
    cmd.TorqueStep = static_cast<uint8_t>(data.torque_effective_speed);                     // トルク段数
    storeUint(cmd.TorqueADparam, static_cast<int64_t>(data.torque_ad_coefficient * 100000)); // トルクA/D値係数 1/100000
    storeUint(cmd.TorqueOffset, data.torque_ad_offset);                                     // トルクA/Dオフセット
    storeUint(cmd.Gear[0], static_cast<int64_t>(data.torque_1_speed * 100));                // 1段の速係数 1/100
    storeUint(cmd.Gear[1], static_cast<int64_t>(data.torque_2_speed * 100));                // 2段の速係数 1/100
    storeUint(cmd.Gear[2], static_cast<int64_t>(data.torque_3_speed * 100));                // 3段の速係数 1/100
    storeUint(cmd.Gear[3], static_cast<int64_t>(data.torque_4_speed * 100));                // 4段の速係数 1/100
    storeUint(cmd.Gear[4], static_cast<int64_t>(data.torque_5_speed * 100));                // 5段の速係数 1/100
    storeUint(cmd.CompInParam, static_cast<int64_t>(data.press_coefficient * 1000));         // 圧入力係数 1/1000
    storeUint(cmd.CompInMask, static_cast<int64_t>(data.press_mask * 1000));                 // 圧入力マスク 1/1000
    storeUint(cmd.CompInADparam, static_cast<int64_t>(data.presse_ad_coefficient * 100000)); // 圧入力A/D値係数 1/100000
    storeUint(cmd.CompInADoffset, data.press_ad_offset);                                    // 圧入力A/Dオフセット
    storeUint(cmd.FlowParam, static_cast<int64_t>(data.flow_coefficient));                   // 流速係数
    storeUint(cmd.FlowADoffset, 0);                                                         // 流速ADオフセット
    storeUint(cmd.FlowMask, static_cast<int64_t>(data.flow_mask));                           // 流速マスク
    storeUint(cmd.CircleParam, 1000);                                                       // 旋回係数
    cmd.fCompInUp = 0;                                                                      // 上昇時圧入力をOFFしない
    for (int i = 0; i < 5; ++i) {
        storeUint(cmd.TorqueWarning[i], 100);  // トルク警報値1-5
    }
    cmd.HigthAve = 5;                                                          // 高さレベル平均回数
    storeUint(cmd.TorqueUpLimit, static_cast<int64_t>(data.max_torque));       // トルク上限値
    storeUint(cmd.CompInUpLimit, 100);                                         // 圧入力上限値
    storeUint(cmd.wirelessID, 0);                                              // 無線ID
    storeUint(cmd.TorqueParam2, 100);                                          // トルク係数2
    storeUint(cmd.TorqueMask2, 0);                                             // トルクマスク2
    storeUint(cmd.TorqueADparam2, 1);                                          // トルクA/D値係数2
    storeUint(cmd.TorqueOffset2, 0);                                           // トルクA/Dオフセット2
    storeUint(cmd.CompInParam2, 100);                                          // 圧入力係数2
    storeUint(cmd.CompInMask2, 0);                                             // 圧入力マスク2
    storeUint(cmd.CompInADparam2, 1);                                          // 圧入力A/D値係数2
    storeUint(cmd.CompInADoffset2, 0);                                         // 圧入力A/Dオフセット2
    storeUint(cmd.chkOpen, 10);                                                // チャック開の設定値
    storeUint(cmd.chkOpenADparam, 1);                                          // チャック開のA/D係数
    storeUint(cmd.chkOpenOffset, 0);                                           // チャック開のA/Dオフセット
    storeUint(cmd.trqOffset1, 0);                                              // トルクオフセット1
    storeUint(cmd.trqOffset2, 0);                                              // トルクオフセット2
    storeUint(cmd.presOffset1, 0);                                             // 圧入力オフセット1
    storeUint(cmd.presOffset2, 0);                                             // 圧入力オフセット2
    storeUint(cmd.kajyuParam, 0);                                              // 荷重係数
    storeUint(cmd.kajyuMask, 0);                                               // 荷重マスク
    storeUint(cmd.kajyuADparam, 0);                                            // 荷重A/D係数
    storeUint(cmd.kajyuADoffset, 0);                                           // 荷重A/Dオフセット
    storeUint(cmd.flowLimit, 0);                                               // 流量上限以上ゼロ
    storeUint(cmd.Gear02[0], static_cast<int64_t>(data.torque_6_speed * 100)); // 6段の速係数 1/100
    storeUint(cmd.Gear02[1], static_cast<int64_t>(data.torque_7_speed * 100)); // 7段の速係数 1/100
    storeUint(cmd.Gear02[2], static_cast<int64_t>(data.torque_8_speed * 100)); // 8段の速係数 1/100
    storeUint(cmd.ultrasoundSyatai, 0);                                        // 車体浮き係数
}

// [0xAB] 建柱車用設定の初期値を入れる。長さは 1/1000、角度は 1/100
void fillCmdAB(CmdAB& cmd, const ParamAB& data) {
    std::memset(&cmd, 0, sizeof(cmd));  // 未設定項目は 0
    storeUint(cmd.kihonBoomLen, static_cast<int64_t>(data.basic_boom_len * 1000));     // 基本ブーム長 1/1000(m)
    storeUint(cmd.hojyoJibuLen, static_cast<int64_t>(data.auxiliary_jib_len * 1000));  // 補助ジブ長 1/1000(m)
    storeUint(cmd.boomLenParam, 100000);   // ブーム長係数 1/100000
    storeUint(cmd.boomLenOffset, 0);       // ブーム長オフセット
    storeUint(cmd.boomKakuParam, 0);       // ブーム角係数
    storeUint(cmd.bommKakuOffset, 0);      // ブーム角オフセット
    storeUint(cmd.suichokuParam, 0);       // 垂直計係数
    storeUint(cmd.suichokuOffset, 0);      // 垂直計オフセット
    cmd.fUkiUp = 0;                        // 浮き上がり補正なし
    storeUint(cmd.UkiUpX, 2030);           // 浮き上がり補正X 1(mm)
    storeUint(cmd.UkiUpY, 1895);           // 浮き上がり補正Y 1(mm)
    cmd.fTawami = 0;                       // たわみ補正なし
    storeUint(cmd.tawami, 200);            // たわみ補正
    storeUint(cmd.MaxDepthSpeed, static_cast<int64_t>(data.max_depth_speed * 1000));  // 最大掘削速度 1/1000(m/分)
    storeUint(cmd.MaxRoteSpeed, static_cast<int64_t>(data.max_rpm_speed * 1000));     // 最大回転速度 1/1000(rpm)
    storeUint(cmd.boomLenTeihi, 48);       // ブーム長抵抗比 1/1000
    storeUint(cmd.boomKakuTeihi, 48);      // ブーム角抵抗比 1/1000
    storeUint(cmd.daisyaKakuParam, 1);     // 台車角係数
    cmd.tawamiHoseiNum = 8;                // たわみ補正設定数
    storeUint(cmd.tawamiHosei[0], 29);     // たわみ補正０
    storeUint(cmd.tawamiHosei[1], 32);     // たわみ補正１
    storeUint(cmd.tawamiHosei[2], 35);     // たわみ補正２
    storeUint(cmd.tawamiHosei[3], 53);     // たわみ補正３
    storeUint(cmd.tawamiHosei[4], 61);     // たわみ補正４
    storeUint(cmd.tawamiHosei[5], 69);     // たわみ補正５
    storeUint(cmd.tawamiHosei[6], 77);     // たわみ補正６
    storeUint(cmd.tawamiHosei[7], 250);    // たわみ補正７
    storeUint(cmd.tawamiHosei[8], 343);    // たわみ補正８
    cmd.boomMode = 3;                      // ブーム長設定モード
    for (int i = 0; i < 4; ++i) {
        storeUint(cmd.boomLen[i], -9999);  // ブーム長０,２,４,６ 未設定
    }
    storeUint(cmd.boomLenMaxLen, 8);       // ブーム長max長さ
    storeUint(cmd.boomLenMax, -9999);      // ブーム長max 未設定
    for (int i = 0; i < 5; ++i) {
        storeUint(cmd.boomKaku[i], -9999); // ブーム角０,２０,４０,６０,８０ 未設定
    }
    storeUint(cmd.suichokuStartLen, 12);   // 垂直補正開始ブーム長
    storeUint(cmd.suichokuStartKaku, 60);  // 垂直補正開始ブーム角
    storeUint(cmd.suichokuEndLen, 7600);   // 垂直補正終了ブーム長
    storeUint(cmd.suichokuEndKaku, 0);     // 垂直補正終了ブーム角
    storeUint(cmd.suichokuHosei, 0);       // 垂直補正値
    storeUint(cmd.cylinderX, static_cast<int64_t>(data.cirin_x * 1000));               // シリンダーX支点 1/1000(m)
    storeUint(cmd.cylinderY, static_cast<int64_t>(data.cirin_y * 1000));               // シリンダーY支点 1/1000(m)
    storeUint(cmd.cylinderKaku[0], static_cast<int64_t>(data.cirin_00 * 100));         // シリンダー角 0度 1/100
    storeUint(cmd.cylinderKaku[1], static_cast<int64_t>(data.cirin_20 * 100));         // シリンダー角 20度 1/100
    storeUint(cmd.cylinderKaku[2], static_cast<int64_t>(data.cirin_40 * 100));         // シリンダー角 40度 1/100
    storeUint(cmd.cylinderKaku[3], static_cast<int64_t>(data.cirin_60 * 100));         // シリンダー角 60度 1/100
    storeUint(cmd.cylinderKaku[4], static_cast<int64_t>(data.cirin_80 * 100));         // シリンダー角 80度 1/100
    storeUint(cmd.boomWait, static_cast<int64_t>(data.boom_weight * 1000));            // ブーム自重 1/1000(kg)
    storeUint(cmd.ogaWait, static_cast<int64_t>(data.oga_weight * 1000));              // オーガ自重 1/1000(kg)
    storeUint(cmd.cylinderInPai, static_cast<int64_t>(data.cirin_Inner * 1000));       // シリンダー内径 1/1000(mm)
    storeUint(cmd.cylinderOutPai, static_cast<int64_t>(data.cirin_outer * 1000));      // シリンダー軸径 1/1000(mm)
    storeUint(cmd.slantFRwarning, 500);                                                // 前後傾斜計警報
    cmd.boomSettingMode = 3;                                                           // ブーム角設定モード
    storeUint(cmd.boomLenAwaseLen, static_cast<int64_t>(data.boom_len_matching * 1000));     // ブーム長合わせ（長）1/1000(m)
    storeUint(cmd.boomLenAwaseAD, static_cast<int64_t>(data.boom_len_ad_matching));          // ブーム長合わせ（A/D）
    storeUint(cmd.boomKakuAwaseKaku, static_cast<int64_t>(data.boom_angle_matching * 1000)); // ブーム角合わせ（角）1/1000(度)
    storeUint(cmd.boomKakuAwaseAD, static_cast<int64_t>(data.boom_angle_ad_matching));       // ブーム角合わせ（A/D）
}

// [0x50] Sin-Q用ブーム長テーブル。未設定のADは -9999
void fillCmd50(Cmd50& cmd, const ParamBoomTable& data) {
    std::memset(&cmd, 0, sizeof(cmd));  // 未設定項目は 0
    cmd.fContinue = 0;                  // 初めのパケット
    for (int i = 0; i < 20; ++i) {
        if (i < static_cast<int>(data.boom_len.size())) {
            storeUint(cmd.dat[i].length, static_cast<int64_t>(data.boom_len[static_cast<std::size_t>(i)] * 1000));  // のび長さ 1/1000
        } else {
            storeUint(cmd.dat[i].length, 0);  // テーブル外は 0
        }
        if (i < static_cast<int>(data.boom_len_ad.size())) {
            storeUint(cmd.dat[i].ad, static_cast<int64_t>(data.boom_len_ad[static_cast<std::size_t>(i)]));  // AD値
        } else {
            storeUint(cmd.dat[i].ad, -9999);  // 未設定の AD
        }
    }
}

// [0x51] Sin-Q用ブーム角テーブル。未設定のADは -9999
void fillCmd51(Cmd51& cmd, const ParamBoomTable& data) {
    std::memset(&cmd, 0, sizeof(cmd));  // 未設定項目は 0
    cmd.fContinue = 0;                  // 初めのパケット
    for (int i = 0; i < 20; ++i) {
        if (i < static_cast<int>(data.boom_angle.size())) {
            storeUint(cmd.dat[i].angle, static_cast<int64_t>(data.boom_angle[static_cast<std::size_t>(i)] * 1000));  // 角度 1/1000(度)
        } else {
            storeUint(cmd.dat[i].angle, 0);  // テーブル外は 0
        }
        if (i < static_cast<int>(data.boom_angle_ad.size())) {
            storeUint(cmd.dat[i].ad, static_cast<int64_t>(data.boom_angle_ad[static_cast<std::size_t>(i)]));  // AD値
        } else {
            storeUint(cmd.dat[i].ad, -9999);  // 未設定の AD
        }
    }
}

// [0xA7] 定回転数設定。目標回転は m毎回転 × 改良長 / 100
void fillCmdA7(CmdRevSettingDef& cmd, int depth_target_mm, int space_dig_mm, int mrev,
               int kairyo_len_mm, int wing_cut_up, int wing_cut_down) {
    std::memset(&cmd, 0, sizeof(cmd));  // 未設定項目は 0
    storeUint(cmd.DepthTarget, depth_target_mm);  // 目標深度
    storeUint(cmd.SpaceDig, space_dig_mm);        // 空堀長
    cmd.fControl = 0;                             // 制御なし
    storeUint(cmd.RevSetUnderM, mrev);            // 設定回転（下）
    storeUint(cmd.RevSetOverM, mrev);             // 設定回転（上）
    storeUint(cmd.RevTarget, static_cast<int>(mrev * kairyo_len_mm / 100.0));  // 目標回転
    cmd.WingCutUp = static_cast<uint8_t>(wing_cut_up);      // 羽切り上昇
    cmd.WingCutDown = static_cast<uint8_t>(wing_cut_down);  // 羽切り下降
    cmd.fAutoStop = 0;                            // 自動停止なし
    storeUint(cmd.fAutoStopIncrease, 0);          // 自動停止（上昇）
    storeUint(cmd.fAutoStopLowering, 0);          // 自動停止（下降）
}
