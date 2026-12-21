#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

constexpr uint8_t kCmdVersion = 0x12;
constexpr bool kCmdVersion0x12 = true;
constexpr std::size_t kCmdDataSize = 256;

#pragma pack(push, 1)

struct Cmd20 {
    uint8_t sensa;
    uint8_t kusakuspeed[3];
    uint8_t kusakushindo[3];
    uint8_t kaitenspeed[2];
    uint8_t sekisankaiten[3];
    uint8_t toruku[3];
    uint8_t atsuinput[3];
    uint8_t ryuspeed[2];
    uint8_t sekisanryu[2];
    uint8_t keisyakeizengo[2];
    uint8_t keisyakeisayu[2];
    uint8_t torukudansu;
    uint8_t ogachaku;
    uint8_t syoukokakou;
    uint8_t kannyuchi[3];
    uint8_t shihyochi[3];
    uint8_t ichiX[3];
    uint8_t ichiY[3];
    uint8_t takasalevel[3];
    uint8_t senkai[2];
    uint8_t mgotosekisankaiten[3];
    uint8_t mgotosekisanryu[2];
    uint8_t fExt;
    uint8_t message;
    uint8_t takasalevelken;
    uint8_t suichoku[2];
    uint8_t printer;
    uint8_t fFlowDetect;
    uint8_t depthReal[3];
    uint8_t ryuspeedHigh;
    uint8_t sekisanryuHigh;
    uint8_t ogaDirection;
    uint8_t kaitenspeedHigh;
    uint8_t torque2[3];
    uint8_t compin2[3];
    uint8_t kajyu[4];
    uint8_t makiOver;
    uint8_t winchUpDown;
    uint8_t boomKaku[2];
    uint8_t flowSpeed2[3];
    uint8_t flowSum2[3];
    uint8_t readerHeight[3];
    uint8_t pressDepth[3];
    uint8_t stepCtrl;
    uint8_t filler2;
    uint8_t EmergencyStop;
    uint8_t cementAdd;
    uint8_t TorqueDancoeffi[2];
    uint8_t fStopEV;
    uint8_t torqueSetting[2];
    uint8_t BoomLen[3];
    uint8_t BoomKaku1[2];
    uint8_t thermometer[2];
    uint8_t mainPulse[4];
    uint8_t N_WireState[2];
    uint8_t presPower1[3];
    uint8_t presPower2[3];
    uint8_t BoomOga[3];
    uint8_t bumdeg_n[4][2];
    uint8_t mjs;
    uint8_t mjsStep[2];
    uint8_t AutoRam;
    uint8_t IndexDepth;
    uint8_t Blow;
    uint8_t RamPhase;
};

struct Cmd28 {
    uint8_t sensa;
    uint8_t kusakuspeed[3];
    uint8_t kusakushindo[3];
    uint8_t kaitenspeed[2];
    uint8_t sekisankaiten[3];
    uint8_t toruku[3];
    uint8_t atsuinput[3];
    uint8_t ryuspeed[2];
    uint8_t sekisanryu[2];
    uint8_t keisyakeizengo[2];
    uint8_t keisyakeisayu[2];
    uint8_t torukudansu;
    uint8_t ogachaku;
    uint8_t syoukokakou;
    uint8_t kannyuchi[3];
    uint8_t shihyochi[3];
    uint8_t ichiX[3];
    uint8_t ichiY[3];
    uint8_t takasalevel[3];
    uint8_t senkai[2];
    uint8_t mgotosekisankaiten[3];
    uint8_t mgotosekisanryu[2];
    uint8_t fExt;
    uint8_t message;
    uint8_t mainPulse[4];
    uint8_t assistantPulse[4];
    uint8_t subPulse[4];
    uint8_t revPulse[4];
    uint8_t torqueAD[2];
    uint8_t torqueStepAD[2];
    uint8_t torqueStepCoef[2];
    uint8_t pressureAD[2];
    uint8_t flowingSpeedAD[2];
    uint8_t clinometerFrontAD[2];
    uint8_t clinometerSideAD[2];
    uint8_t p_condition;
    uint8_t check_height;
    uint8_t Torque_press[3];
    uint8_t Atsunyu_press[3];
    uint8_t suichokukei[2];
    uint8_t bumlen[3];
    uint8_t bumdeg[2];
    uint8_t daisyadeg[2];
    uint8_t bumdeg_n[4][2];
    uint8_t bumLenAD[2];
    uint8_t bumdegAD[2];
    uint8_t daisyadeg_ad[2];
    uint8_t bumdeg_n_ad[4][2];
    uint8_t fFlowDetect;
    uint8_t depthReal[3];
    uint8_t ryuspeedHigh;
    uint8_t sekisanryuHigh;
    uint8_t ogaDirection;
    uint8_t kaitenspeedHigh;
    uint8_t opticalSW;
    uint8_t torque2[3];
    uint8_t torque2pres[3];
    uint8_t torque2AD[2];
    uint8_t pres2[3];
    uint8_t pres2pres[3];
    uint8_t pres2AD[2];
    uint8_t chackPres[3];
    uint8_t chackPresAD[2];
    uint8_t MainDepth[3];
    uint8_t SupDepth[3];
    uint8_t SuBDepth[3];
    uint8_t kajyu[4];
    uint8_t kajyuAD[2];
    uint8_t kamaki;
    uint8_t winch;
    uint8_t SwingAngle[2];
    uint8_t SwingAngleAd[2];
    uint8_t presPower1[3];
    uint8_t presPower2[3];
    uint8_t BoomOga[3];
    uint8_t BoomOgaAd[2];
    uint8_t Boom1LenB[3];
};

struct Cmd50Dat {
    uint8_t length[3];
    uint8_t ad[2];
};

struct Cmd50 {
    uint8_t fContinue;
    Cmd50Dat dat[20];
};

struct Cmd51Dat {
    uint8_t angle[3];
    uint8_t ad[2];
};

struct Cmd51 {
    uint8_t fContinue;
    Cmd51Dat dat[20];
};

struct Cmd81 {
    uint8_t depth[3];
};

struct Cmd82 {
    uint8_t rote[3];
};

struct Cmd83 {
    uint8_t flow[2];
};

struct Cmd90 {
    uint8_t depthe_pause;
    uint8_t rote_pause;
    uint8_t flow_pause;
    uint8_t slant_pause;
    uint8_t flow2_pause;
    uint8_t reader_pause;
};

struct CmdA0 {
    uint8_t WorkSyu;
    uint8_t CompSyu;
    uint8_t Flow;
    uint8_t Slant;
    uint8_t SpeedCtrl;
    uint8_t DepthSupple;
    uint8_t DepthSub;
    uint8_t AltitudeLevSyu;
    uint8_t Circle;
    uint8_t IndexSyu;
    uint8_t PrRpm;
    uint8_t DepthGoal[3];
    uint8_t FlowGoal[2];
    uint8_t EverySet;
    uint8_t EmptyDig;
    uint8_t Wing;
    uint8_t PrickSyu;
    uint8_t KugiriSyuM;
    uint8_t FlowEmptyAdd;
    uint8_t RpmEmptyAdd;
    uint8_t DepthSencer;
    uint8_t DirectDetect;
    uint8_t TorqueSencer;
    uint8_t Warning[4];
    uint8_t RpmSyu;
    uint8_t MesStartZero;
    uint8_t OgaChaku;
    uint8_t DAselect[6];
    uint8_t Filler[2];
    uint8_t RevCtrl;
    uint8_t FlowCtrl;
    uint8_t FullAuto;
    uint8_t TorqueOverStop;
    uint8_t CompOverStop;
    uint8_t FlowInput;
    uint8_t DepthValueF;
    uint8_t FlowCheck;
    uint8_t rpmInSelect;
    uint8_t rpmhoukou;
    uint8_t compsencerKind;
    uint8_t pgachakuKind;
    uint8_t supDEpthSencer;
    uint8_t kajyuSencer;
    uint8_t kamaki;
    uint8_t winchSencer;
    uint8_t winchMode;
    uint8_t flow2;
    uint8_t DA[6];
    uint8_t filler[2];
    uint8_t readHight;
    uint8_t stepCtrl;
    uint8_t fAutoDrive;
    uint8_t depthcontrol;
    uint8_t body_float;
    uint8_t AugerChuckPressure;
    uint8_t fUPS;
    uint8_t settingTorque;
    uint8_t presPowerSel1;
    uint8_t presPowerSel2;
    uint8_t thermometer;
    uint8_t totalFlowSpeed;
    uint8_t N_WirelessDpeht;
    uint8_t BoomOga;
    uint8_t RoteConV;
    uint8_t mjs;
    uint8_t fDepthMedian;
    uint8_t DepthMedianValue;
};

struct CmdA1 {
    uint8_t DepthParan[3];
    uint8_t SupDepthParam[3];
    uint8_t DupDepthParan[3];
    uint8_t RevParam[3];
    uint8_t TorqueParam[3];
    uint8_t TorqueMask[3];
    uint8_t TorqueStep;
    uint8_t TorqueADparam[3];
    uint8_t TorqueOffset[3];
    uint8_t Gear[5][2];
    uint8_t CompInParam[3];
    uint8_t CompInMask[3];
    uint8_t CompInADparam[3];
    uint8_t CompInADoffset[3];
    uint8_t FlowParam[2];
    uint8_t FlowADoffset[2];
    uint8_t FlowMask[2];
    uint8_t CircleParam[3];
    uint8_t fCompInUp;
    uint8_t TorqueWarning[5][3];
    uint8_t HigthAve;
    uint8_t TorqueUpLimit[3];
    uint8_t CompInUpLimit[3];
    uint8_t wirelessID[4];
    uint8_t TorqueParam2[3];
    uint8_t TorqueMask2[3];
    uint8_t TorqueADparam2[3];
    uint8_t TorqueOffset2[3];
    uint8_t CompInParam2[3];
    uint8_t CompInMask2[3];
    uint8_t CompInADparam2[3];
    uint8_t CompInADoffset2[3];
    uint8_t chkOpen[3];
    uint8_t chkOpenADparam[3];
    uint8_t chkOpenOffset[3];
    uint8_t trqOffset1[3];
    uint8_t trqOffset2[3];
    uint8_t presOffset1[3];
    uint8_t presOffset2[3];
    uint8_t kajyuParam[4];
    uint8_t kajyuMask[4];
    uint8_t kajyuADparam[3];
    uint8_t kajyuADoffset[3];
    uint8_t flowLimit[2];
    uint8_t Gear02[3][2];
    uint8_t ultrasoundSyatai[3];
};

struct CmdRevSettingDef {
    uint8_t DepthTarget[3];
    uint8_t SpaceDig[3];
    uint8_t fControl;
    uint8_t RevSetUnderM[3];
    uint8_t RevSetOverM[3];
    uint8_t RevTarget[3];
    uint8_t WingCutUp;
    uint8_t WingCutDown;
    uint8_t fAutoStop;
    uint8_t fAutoStopIncrease[3];
    uint8_t fAutoStopLowering[3];
};

struct CmdAA {
    uint8_t control_mode;
};

struct CmdAB {
    uint8_t kihonBoomLen[3];
    uint8_t hojyoJibuLen[3];
    uint8_t boomLenParam[3];
    uint8_t boomLenOffset[3];
    uint8_t boomKakuParam[3];
    uint8_t bommKakuOffset[3];
    uint8_t suichokuParam[3];
    uint8_t suichokuOffset[3];
    uint8_t fUkiUp;
    uint8_t UkiUpX[2];
    uint8_t UkiUpY[2];
    uint8_t fTawami;
    uint8_t tawami[2];
    uint8_t MaxDepthSpeed[3];
    uint8_t MaxRoteSpeed[3];
    uint8_t boomLenTeihi[3];
    uint8_t boomKakuTeihi[3];
    uint8_t daisyaKakuParam[3];
    uint8_t tawamiHoseiNum;
    uint8_t tawamiHosei[9][2];
    uint8_t boomMode;
    uint8_t boomLen[4][2];
    uint8_t boomLenMaxLen[3];
    uint8_t boomLenMax[2];
    uint8_t boomKaku[5][2];
    uint8_t suichokuStartLen[3];
    uint8_t suichokuStartKaku[2];
    uint8_t suichokuEndLen[3];
    uint8_t suichokuEndKaku[2];
    uint8_t suichokuHosei[2];
    uint8_t cylinderX[3];
    uint8_t cylinderY[3];
    uint8_t cylinderKaku[5][2];
    uint8_t boomWait[3];
    uint8_t ogaWait[3];
    uint8_t cylinderInPai[3];
    uint8_t cylinderOutPai[3];
    uint8_t slantFRwarning[2];
    uint8_t boomSettingMode;
    uint8_t boomLenAwaseLen[3];
    uint8_t boomLenAwaseAD[2];
    uint8_t boomKakuAwaseKaku[3];
    uint8_t boomKakuAwaseAD[2];
};

struct CmdAE {
    uint8_t interval[2];
};

struct CmdC1 {
    uint8_t ver_contorol;
};

struct SendData {
    uint8_t head[4];
    uint8_t version;
    uint8_t identifier;
    uint8_t len;
    uint8_t data[kCmdDataSize];
};

#pragma pack(pop)

struct Packet {
    uint8_t identifier = 0;
    std::vector<uint8_t> payload;
};

struct ParamA0 {
    int work_syu = 0;
    int pressure_kind = 1;
    int kara_flow = 0;
    int kara_rote = 0;
    int torque_sencer = 0;
    int pressure_sencer = 0;
};

struct ParamA1 {
    double rotation_coefficient = 1.0;
    double torque_coefficient = 1.0;
    double torque_mask = 0.0;
    int torque_effective_speed = 1;
    double torque_ad_coefficient = 1.0;
    int torque_ad_offset = 0;
    double torque_1_speed = 1.0;
    double torque_2_speed = 1.0;
    double torque_3_speed = 1.0;
    double torque_4_speed = 1.0;
    double torque_5_speed = 1.0;
    double torque_6_speed = 1.0;
    double torque_7_speed = 1.0;
    double torque_8_speed = 1.0;
    double press_coefficient = 1.0;
    double press_mask = 0.0;
    double presse_ad_coefficient = 1.0;
    int press_ad_offset = 0;
    double flow_coefficient = 1.0;
    double flow_mask = 0.0;
    double max_torque = 100.0;
};

struct ParamAB {
    double basic_boom_len = 0.0;
    double auxiliary_jib_len = 0.0;
    double max_depth_speed = 1.0;
    double max_rpm_speed = 1.0;
    double cirin_x = 0.0;
    double cirin_y = 0.0;
    double cirin_00 = 0.0;
    double cirin_20 = 0.0;
    double cirin_40 = 0.0;
    double cirin_60 = 0.0;
    double cirin_80 = 0.0;
    double boom_weight = 0.0;
    double oga_weight = 0.0;
    double cirin_Inner = 0.0;
    double cirin_outer = 0.0;
    double boom_len_matching = 0.0;
    double boom_len_ad_matching = 0.0;
    double boom_angle_matching = 0.0;
    double boom_angle_ad_matching = 0.0;
};

struct ParamBoomTable {
    std::vector<double> boom_len;
    std::vector<double> boom_len_ad;
    std::vector<double> boom_angle;
    std::vector<double> boom_angle_ad;
};

void storeUint(uint8_t* buf, std::size_t size, int64_t value);

template <std::size_t N>
void storeUint(uint8_t (&buf)[N], int64_t value) {
    storeUint(buf, N, value);
}

int64_t getDataFromSerial(const uint8_t* data, std::size_t length, bool unsigned_value = true);

void setHeaderCode(SendData& send_data, uint8_t identifier, uint8_t length);
int calcCheckCode(SendData& send_data);
std::vector<uint8_t> packetBytes(const SendData& send_data, int packet_len);

bool takePacket(std::vector<uint8_t>& buf, Packet& packet);
std::string toHex(const uint8_t* data, std::size_t length);
std::string formatCmd20(const Cmd20& cmd);
std::string formatCmd28(const Cmd28& cmd);

void fillCmdA0(CmdA0& cmd, const ParamA0& data);
void fillCmdA1(CmdA1& cmd, const ParamA1& data);
void fillCmdAB(CmdAB& cmd, const ParamAB& data);
void fillCmd50(Cmd50& cmd, const ParamBoomTable& data);
void fillCmd51(Cmd51& cmd, const ParamBoomTable& data);
void fillCmdA7(CmdRevSettingDef& cmd, int depth_target_mm, int space_dig_mm, int mrev,
               int kairyo_len_mm, int wing_cut_up, int wing_cut_down);
