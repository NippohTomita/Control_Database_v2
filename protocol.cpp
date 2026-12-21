#include "protocol.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <sstream>

void storeUint(uint8_t* buf, std::size_t size, int64_t value) {
    const uint64_t bits = static_cast<uint64_t>(value);
    for (std::size_t i = 0; i < size; ++i) {
        const std::size_t shift = (size - 1 - i) * 8;
        buf[i] = static_cast<uint8_t>((bits >> shift) & 0xFF);
    }
}

int64_t getDataFromSerial(const uint8_t* data, std::size_t length, bool unsigned_value) {
    if (data == nullptr || length == 0) {
        return 0;
    }
    int64_t value = 0;
    for (std::size_t i = 0; i < length; ++i) {
        value <<= 8;
        int byte = data[i];
        if (i == 0 && !unsigned_value && byte >= 0x80) {
            byte -= 0x100;
        }
        value += byte;
    }
    return value;
}

void setHeaderCode(SendData& send_data, uint8_t identifier, uint8_t length) {
    send_data.head[0] = 0x00;
    send_data.head[1] = 0xFF;
    send_data.head[2] = 0xFF;
    send_data.head[3] = 0xFF;
    send_data.version = kCmdVersion;
    send_data.identifier = identifier;
    if (kCmdVersion0x12) {
        send_data.len = length;
    } else {
        send_data.len = static_cast<uint8_t>((length << 1) & 0xFF);
    }
}

int calcCheckCode(SendData& send_data) {
    const int length = kCmdVersion0x12 ? send_data.len : (send_data.len >> 1);

    std::vector<uint8_t> stuffed;
    stuffed.reserve(static_cast<std::size_t>(length) * 2);
    for (int i = 0; i < length; ++i) {
        const uint8_t value = send_data.data[i];
        stuffed.push_back(value);
        if (value == 0xFF) {
            stuffed.push_back(0x00);
        }
    }
    const int num = static_cast<int>(stuffed.size());

    int checksum_count = 0;
    int checksum_index = 0;
    if (kCmdVersion0x12) {
        send_data.len = static_cast<uint8_t>(num & 0xFF);
        checksum_count = num + 3;
        checksum_index = num + 7;
    } else {
        send_data.len = static_cast<uint8_t>((num << 1) & 0xFF);
        checksum_count = num + 4;
        checksum_index = num + 8;
    }

    const int copy_len = std::min(num, static_cast<int>(kCmdDataSize));
    for (int i = 0; i < copy_len; ++i) {
        send_data.data[i] = stuffed[static_cast<std::size_t>(i)];
    }

    auto* raw = reinterpret_cast<uint8_t*>(&send_data);
    const int version_offset = static_cast<int>(offsetof(SendData, version));
    uint8_t total = 0;
    for (int i = 0; i < checksum_count; ++i) {
        total = static_cast<uint8_t>(total + raw[version_offset + i]);
    }
    raw[checksum_index] = total;
    return num + 8;
}

std::vector<uint8_t> packetBytes(const SendData& send_data, int packet_len) {
    const auto* raw = reinterpret_cast<const uint8_t*>(&send_data);
    return std::vector<uint8_t>(raw, raw + packet_len);
}

bool takePacket(std::vector<uint8_t>& buf, Packet& packet) {
    const uint8_t header[4] = {0x00, 0xFF, 0xFF, 0xFF};

    while (true) {
        auto it = std::search(buf.begin(), buf.end(), std::begin(header), std::end(header));
        if (it == buf.end()) {
            if (buf.size() > 3) {
                buf.erase(buf.begin(), buf.end() - 3);
            }
            return false;
        }
        if (it != buf.begin()) {
            buf.erase(buf.begin(), it);
        }
        if (buf.size() < 7) {
            return false;
        }

        int num = 0;
        int packet_size = 0;
        int checksum_count = 0;
        int checksum_index = 0;
        if (kCmdVersion0x12) {
            num = buf[6];
            packet_size = num + 8;
            checksum_count = num + 3;
            checksum_index = num + 7;
        } else {
            num = buf[6] >> 1;
            packet_size = num + 9;
            checksum_count = num + 4;
            checksum_index = num + 8;
        }
        if (static_cast<int>(buf.size()) < packet_size) {
            return false;
        }

        uint8_t total = 0;
        for (int i = 0; i < checksum_count; ++i) {
            total = static_cast<uint8_t>(total + buf[4 + i]);
        }
        if (total != buf[static_cast<std::size_t>(checksum_index)]) {
            buf.erase(buf.begin());
            continue;
        }

        std::vector<uint8_t> payload;
        payload.reserve(static_cast<std::size_t>(num));
        int i = 0;
        while (i < num) {
            payload.push_back(buf[7 + i]);
            if (buf[7 + i] == 0xFF && i + 1 < num && buf[7 + i + 1] == 0x00) {
                i += 2;
            } else {
                i += 1;
            }
        }

        packet.identifier = buf[5];
        packet.payload = std::move(payload);
        buf.erase(buf.begin(), buf.begin() + packet_size);
        return true;
    }
}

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

double scaled(const uint8_t* data, std::size_t length, double scale, bool unsigned_value = true) {
    return static_cast<double>(getDataFromSerial(data, length, unsigned_value)) / scale;
}

}  // namespace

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

std::string formatCmd28(const Cmd28& cmd) {
    std::ostringstream oss;
    oss << "[0x28] 深度=" << scaled(cmd.kusakushindo, 3, 1000.0, false) << " m"
        << " 実深度=" << scaled(cmd.depthReal, 3, 1000.0, false) << " m"
        << " トルクAD=" << getDataFromSerial(cmd.torqueAD, 2)
        << " 圧入力AD=" << getDataFromSerial(cmd.pressureAD, 2)
        << " 主深度パルス=" << getDataFromSerial(cmd.mainPulse, 4);
    return oss.str();
}

void fillCmdA0(CmdA0& cmd, const ParamA0& data) {
    std::memset(&cmd, 0, sizeof(cmd));
    cmd.WorkSyu = static_cast<uint8_t>(data.work_syu);
    cmd.CompSyu = static_cast<uint8_t>(data.pressure_kind);
    cmd.Flow = 1;
    cmd.Slant = 1;
    cmd.SpeedCtrl = 0;
    cmd.DepthSupple = 0;
    cmd.DepthSub = 0;
    cmd.AltitudeLevSyu = 0;
    cmd.Circle = 0;
    cmd.IndexSyu = 0;
    cmd.PrRpm = 1;
    storeUint(cmd.DepthGoal, 10);
    storeUint(cmd.FlowGoal, 1000);
    cmd.EverySet = 0;
    cmd.EmptyDig = 1;
    cmd.Wing = 1;
    cmd.PrickSyu = 0;
    cmd.KugiriSyuM = 0;
    cmd.FlowEmptyAdd = static_cast<uint8_t>(data.kara_flow);
    cmd.RpmEmptyAdd = static_cast<uint8_t>(data.kara_rote);
    cmd.DepthSencer = 0;
    cmd.DirectDetect = 0;
    cmd.TorqueSencer = static_cast<uint8_t>(data.torque_sencer);
    cmd.Warning[0] = 8;
    cmd.Warning[1] = 2;
    cmd.Warning[2] = 3;
    cmd.Warning[3] = 4;
    cmd.RpmSyu = 0;
    cmd.MesStartZero = 0;
    cmd.OgaChaku = 0;
    cmd.RevCtrl = 0;
    cmd.FlowCtrl = 0;
    cmd.FullAuto = 0;
    cmd.TorqueOverStop = 0;
    cmd.CompOverStop = 0;
    cmd.FlowInput = 0;
    cmd.DepthValueF = 0;
    cmd.FlowCheck = 0;
    cmd.rpmInSelect = 0;
    cmd.rpmhoukou = 0;
    cmd.compsencerKind = static_cast<uint8_t>(data.pressure_sencer);
    cmd.pgachakuKind = 0;
    cmd.supDEpthSencer = 0;
    cmd.kajyuSencer = 0;
    cmd.kamaki = 0;
    cmd.winchSencer = 0;
    cmd.winchMode = 0;
    cmd.flow2 = 0;
    cmd.DAselect[0] = 1;
    cmd.DAselect[1] = 2;
    cmd.DAselect[2] = 3;
    cmd.DAselect[3] = 4;
    cmd.DAselect[4] = 0;
    cmd.DAselect[5] = 0;
    storeUint(cmd.Filler, 0);
    cmd.readHight = 0;
    cmd.stepCtrl = 0;
    cmd.fAutoDrive = 0;
    cmd.depthcontrol = 0;
    cmd.body_float = 0;
    cmd.AugerChuckPressure = 0;
    cmd.fUPS = 0;
    cmd.settingTorque = 0;
    cmd.presPowerSel1 = 0;
    cmd.presPowerSel2 = 0;
    cmd.thermometer = 0;
    cmd.totalFlowSpeed = 0;
    cmd.N_WirelessDpeht = 0;
    cmd.BoomOga = 0;
    cmd.RoteConV = 0;
    cmd.mjs = 0;
    cmd.fDepthMedian = 0;
    cmd.DepthMedianValue = 0;
}

void fillCmdA1(CmdA1& cmd, const ParamA1& data) {
    std::memset(&cmd, 0, sizeof(cmd));
    storeUint(cmd.DepthParan, 1000);
    storeUint(cmd.SupDepthParam, 5000);
    storeUint(cmd.DupDepthParan, 5000);
    storeUint(cmd.RevParam, static_cast<int64_t>(data.rotation_coefficient * 100));
    storeUint(cmd.TorqueParam, static_cast<int64_t>(data.torque_coefficient * 1000));
    storeUint(cmd.TorqueMask, static_cast<int64_t>(data.torque_mask * 1000));
    cmd.TorqueStep = static_cast<uint8_t>(data.torque_effective_speed);
    storeUint(cmd.TorqueADparam, static_cast<int64_t>(data.torque_ad_coefficient * 100000));
    storeUint(cmd.TorqueOffset, data.torque_ad_offset);
    storeUint(cmd.Gear[0], static_cast<int64_t>(data.torque_1_speed * 100));
    storeUint(cmd.Gear[1], static_cast<int64_t>(data.torque_2_speed * 100));
    storeUint(cmd.Gear[2], static_cast<int64_t>(data.torque_3_speed * 100));
    storeUint(cmd.Gear[3], static_cast<int64_t>(data.torque_4_speed * 100));
    storeUint(cmd.Gear[4], static_cast<int64_t>(data.torque_5_speed * 100));
    storeUint(cmd.CompInParam, static_cast<int64_t>(data.press_coefficient * 1000));
    storeUint(cmd.CompInMask, static_cast<int64_t>(data.press_mask * 1000));
    storeUint(cmd.CompInADparam, static_cast<int64_t>(data.presse_ad_coefficient * 100000));
    storeUint(cmd.CompInADoffset, data.press_ad_offset);
    storeUint(cmd.FlowParam, static_cast<int64_t>(data.flow_coefficient));
    storeUint(cmd.FlowADoffset, 0);
    storeUint(cmd.FlowMask, static_cast<int64_t>(data.flow_mask));
    storeUint(cmd.CircleParam, 1000);
    cmd.fCompInUp = 0;
    for (int i = 0; i < 5; ++i) {
        storeUint(cmd.TorqueWarning[i], 100);
    }
    cmd.HigthAve = 5;
    storeUint(cmd.TorqueUpLimit, static_cast<int64_t>(data.max_torque));
    storeUint(cmd.CompInUpLimit, 100);
    storeUint(cmd.wirelessID, 0);
    storeUint(cmd.TorqueParam2, 100);
    storeUint(cmd.TorqueMask2, 0);
    storeUint(cmd.TorqueADparam2, 1);
    storeUint(cmd.TorqueOffset2, 0);
    storeUint(cmd.CompInParam2, 100);
    storeUint(cmd.CompInMask2, 0);
    storeUint(cmd.CompInADparam2, 1);
    storeUint(cmd.CompInADoffset2, 0);
    storeUint(cmd.chkOpen, 10);
    storeUint(cmd.chkOpenADparam, 1);
    storeUint(cmd.chkOpenOffset, 0);
    storeUint(cmd.trqOffset1, 0);
    storeUint(cmd.trqOffset2, 0);
    storeUint(cmd.presOffset1, 0);
    storeUint(cmd.presOffset2, 0);
    storeUint(cmd.kajyuParam, 0);
    storeUint(cmd.kajyuMask, 0);
    storeUint(cmd.kajyuADparam, 0);
    storeUint(cmd.kajyuADoffset, 0);
    storeUint(cmd.flowLimit, 0);
    storeUint(cmd.Gear02[0], static_cast<int64_t>(data.torque_6_speed * 100));
    storeUint(cmd.Gear02[1], static_cast<int64_t>(data.torque_7_speed * 100));
    storeUint(cmd.Gear02[2], static_cast<int64_t>(data.torque_8_speed * 100));
    storeUint(cmd.ultrasoundSyatai, 0);
}

void fillCmdAB(CmdAB& cmd, const ParamAB& data) {
    std::memset(&cmd, 0, sizeof(cmd));
    storeUint(cmd.kihonBoomLen, static_cast<int64_t>(data.basic_boom_len * 1000));
    storeUint(cmd.hojyoJibuLen, static_cast<int64_t>(data.auxiliary_jib_len * 1000));
    storeUint(cmd.boomLenParam, 100000);
    storeUint(cmd.boomLenOffset, 0);
    storeUint(cmd.boomKakuParam, 0);
    storeUint(cmd.bommKakuOffset, 0);
    storeUint(cmd.suichokuParam, 0);
    storeUint(cmd.suichokuOffset, 0);
    cmd.fUkiUp = 0;
    storeUint(cmd.UkiUpX, 2030);
    storeUint(cmd.UkiUpY, 1895);
    cmd.fTawami = 0;
    storeUint(cmd.tawami, 200);
    storeUint(cmd.MaxDepthSpeed, static_cast<int64_t>(data.max_depth_speed * 1000));
    storeUint(cmd.MaxRoteSpeed, static_cast<int64_t>(data.max_rpm_speed * 1000));
    storeUint(cmd.boomLenTeihi, 48);
    storeUint(cmd.boomKakuTeihi, 48);
    storeUint(cmd.daisyaKakuParam, 1);
    cmd.tawamiHoseiNum = 8;
    storeUint(cmd.tawamiHosei[0], 29);
    storeUint(cmd.tawamiHosei[1], 32);
    storeUint(cmd.tawamiHosei[2], 35);
    storeUint(cmd.tawamiHosei[3], 53);
    storeUint(cmd.tawamiHosei[4], 61);
    storeUint(cmd.tawamiHosei[5], 69);
    storeUint(cmd.tawamiHosei[6], 77);
    storeUint(cmd.tawamiHosei[7], 250);
    storeUint(cmd.tawamiHosei[8], 343);
    cmd.boomMode = 3;
    for (int i = 0; i < 4; ++i) {
        storeUint(cmd.boomLen[i], -9999);
    }
    storeUint(cmd.boomLenMaxLen, 8);
    storeUint(cmd.boomLenMax, -9999);
    for (int i = 0; i < 5; ++i) {
        storeUint(cmd.boomKaku[i], -9999);
    }
    storeUint(cmd.suichokuStartLen, 12);
    storeUint(cmd.suichokuStartKaku, 60);
    storeUint(cmd.suichokuEndLen, 7600);
    storeUint(cmd.suichokuEndKaku, 0);
    storeUint(cmd.suichokuHosei, 0);
    storeUint(cmd.cylinderX, static_cast<int64_t>(data.cirin_x * 1000));
    storeUint(cmd.cylinderY, static_cast<int64_t>(data.cirin_y * 1000));
    storeUint(cmd.cylinderKaku[0], static_cast<int64_t>(data.cirin_00 * 100));
    storeUint(cmd.cylinderKaku[1], static_cast<int64_t>(data.cirin_20 * 100));
    storeUint(cmd.cylinderKaku[2], static_cast<int64_t>(data.cirin_40 * 100));
    storeUint(cmd.cylinderKaku[3], static_cast<int64_t>(data.cirin_60 * 100));
    storeUint(cmd.cylinderKaku[4], static_cast<int64_t>(data.cirin_80 * 100));
    storeUint(cmd.boomWait, static_cast<int64_t>(data.boom_weight * 1000));
    storeUint(cmd.ogaWait, static_cast<int64_t>(data.oga_weight * 1000));
    storeUint(cmd.cylinderInPai, static_cast<int64_t>(data.cirin_Inner * 1000));
    storeUint(cmd.cylinderOutPai, static_cast<int64_t>(data.cirin_outer * 1000));
    storeUint(cmd.slantFRwarning, 500);
    cmd.boomSettingMode = 3;
    storeUint(cmd.boomLenAwaseLen, static_cast<int64_t>(data.boom_len_matching * 1000));
    storeUint(cmd.boomLenAwaseAD, static_cast<int64_t>(data.boom_len_ad_matching));
    storeUint(cmd.boomKakuAwaseKaku, static_cast<int64_t>(data.boom_angle_matching * 1000));
    storeUint(cmd.boomKakuAwaseAD, static_cast<int64_t>(data.boom_angle_ad_matching));
}

void fillCmd50(Cmd50& cmd, const ParamBoomTable& data) {
    std::memset(&cmd, 0, sizeof(cmd));
    cmd.fContinue = 0;
    for (int i = 0; i < 20; ++i) {
        if (i < static_cast<int>(data.boom_len.size())) {
            storeUint(cmd.dat[i].length, static_cast<int64_t>(data.boom_len[static_cast<std::size_t>(i)] * 1000));
        } else {
            storeUint(cmd.dat[i].length, 0);
        }
        if (i < static_cast<int>(data.boom_len_ad.size())) {
            storeUint(cmd.dat[i].ad, static_cast<int64_t>(data.boom_len_ad[static_cast<std::size_t>(i)]));
        } else {
            storeUint(cmd.dat[i].ad, -9999);
        }
    }
}

void fillCmd51(Cmd51& cmd, const ParamBoomTable& data) {
    std::memset(&cmd, 0, sizeof(cmd));
    cmd.fContinue = 0;
    for (int i = 0; i < 20; ++i) {
        if (i < static_cast<int>(data.boom_angle.size())) {
            storeUint(cmd.dat[i].angle, static_cast<int64_t>(data.boom_angle[static_cast<std::size_t>(i)] * 1000));
        } else {
            storeUint(cmd.dat[i].angle, 0);
        }
        if (i < static_cast<int>(data.boom_angle_ad.size())) {
            storeUint(cmd.dat[i].ad, static_cast<int64_t>(data.boom_angle_ad[static_cast<std::size_t>(i)]));
        } else {
            storeUint(cmd.dat[i].ad, -9999);
        }
    }
}

void fillCmdA7(CmdRevSettingDef& cmd, int depth_target_mm, int space_dig_mm, int mrev,
               int kairyo_len_mm, int wing_cut_up, int wing_cut_down) {
    std::memset(&cmd, 0, sizeof(cmd));
    storeUint(cmd.DepthTarget, depth_target_mm);
    storeUint(cmd.SpaceDig, space_dig_mm);
    cmd.fControl = 0;
    storeUint(cmd.RevSetUnderM, mrev);
    storeUint(cmd.RevSetOverM, mrev);
    storeUint(cmd.RevTarget, static_cast<int>(mrev * kairyo_len_mm / 100.0));
    cmd.WingCutUp = static_cast<uint8_t>(wing_cut_up);
    cmd.WingCutDown = static_cast<uint8_t>(wing_cut_down);
    cmd.fAutoStop = 0;
    storeUint(cmd.fAutoStopIncrease, 0);
    storeUint(cmd.fAutoStopLowering, 0);
}
