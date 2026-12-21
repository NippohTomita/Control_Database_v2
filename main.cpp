// Raspberry Pi 上で制御部とシリアル通信するプログラム
// Python の SerialComm と同じパケット形式（ヘッダ 00 FF FF FF、版数 0x12）
//
// ビルド:
//   g++ -std=c++17 main.cpp -o test
// 実行:
//   ./test
//   ./test --list
//   ./test /dev/ttyUSB0 9600
//   ./test /dev/serial0 9600

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

constexpr uint8_t kCmdVersion = 0x12;          // パケットの版数
constexpr bool kCmdVersion0x12 = true;         // true のとき長さは実バイト数
constexpr std::size_t kCmdDataSize = 256;      // データ部の最大長

// 送信パケット（版数 0x12）
//   [0..3] ヘッダ 00 FF FF FF
//   [4]    版数 0x12
//   [5]    識別子（コマンド）
//   [6]    データ長。0xFF の直後に 0x00 を足したあとの長さ
//   [7..]  データ
//   末尾   チェックサム。版数からデータ末尾までの合計の下位 1 バイト

#pragma pack(push, 1)

// [0x20] 計測データ 制御部⇒表示部
struct Cmd20 {
    uint8_t sensa;
    uint8_t kusakuspeed[3];         // 掘削速度 1/1000 (m/分)
    uint8_t kusakushindo[3];        // 掘削深度(符号付き) 1/1000(m)
    uint8_t kaitenspeed[2];         // 回転速度 1/100
    uint8_t sekisankaiten[3];       // 積算回転 1/100(回)
    uint8_t toruku[3];              // トルク 1/1000(kN・m) 符号なし
    uint8_t atsuinput[3];           // 圧入力 1/1000(kN)
    uint8_t ryuspeed[2];            // 流速・瞬時流量
    uint8_t sekisanryu[2];          // 積算流量(符号なし)
    uint8_t keisyakeizengo[2];      // 傾斜計前後 1/10(度)
    uint8_t keisyakeisayu[2];       // 傾斜計左右 1/10(度)
    uint8_t torukudansu;            // トルク段数
    uint8_t ogachaku;               // オーガチャック
    uint8_t syoukokakou;            // 上昇・下降
    uint8_t kannyuchi[3];           // 貫入値 1/1000(m/回)
    uint8_t shihyochi[3];           // 指標値 1/1000
    uint8_t ichiX[3];               // 位置X 1/1000(m)
    uint8_t ichiY[3];               // 位置Y 1/1000(m)
    uint8_t takasalevel[3];         // 高さレベル 1/1000(m)
    uint8_t senkai[2];              // 旋回 1/10(度)
    uint8_t mgotosekisankaiten[3];  // m毎積算回転 1/100(回)
    uint8_t mgotosekisanryu[2];     // m毎積算流量
    uint8_t fExt;                   // 拡張機能のフラグ
    uint8_t message;                // メッセージ
    uint8_t takasalevelken;         // 高さレベル検出
    uint8_t suichoku[2];            // 垂直計 1/1000(m)
    uint8_t printer;                // プリンターの状態
    uint8_t fFlowDetect;            // 流量計検出異常
    uint8_t depthReal[3];           // 実深度 1/1000(m)
    uint8_t ryuspeedHigh;           // 流速(上位バイト)
    uint8_t sekisanryuHigh;         // 積算流量(上位バイト)
    uint8_t ogaDirection;           // オーガ方向 0:停止 1:正転 2:逆転
    uint8_t kaitenspeedHigh;        // 回転速度(上位バイト)
    uint8_t torque2[3];             // トルク２ 1/1000(kN・m)
    uint8_t compin2[3];             // 圧入力２ 1/1000(kN)
    uint8_t kajyu[4];               // 荷重（符号付） 1/1000(kg)
    uint8_t makiOver;               // 過巻 0:正常 1:過巻
    uint8_t winchUpDown;            // ウィンチ上下 0:停止 1:上昇 2:下降
    uint8_t boomKaku[2];            // ブーム角(符号付) 1/100(度)
    uint8_t flowSpeed2[3];          // 流速２ (リットル/分)
    uint8_t flowSum2[3];            // 積算流量２ (リットル)
    uint8_t readerHeight[3];        // リーダー高さ（符号付） 1/1000(m)
    uint8_t pressDepth[3];          // 圧入深度（符号付） 1/1000(m)
    uint8_t stepCtrl;               // ステップ制御 0:OFF 1:ON
    uint8_t filler2;                // 自動運転 0:OFF 1:ON
    uint8_t EmergencyStop;          // 非常停止 0:OFF 1:ON
    uint8_t cementAdd;              // セメント追い足し中 0:OFF 1:追足中
    uint8_t TorqueDancoeffi[2];     // トルク段係数 1/10000
    uint8_t fStopEV;                // 停電 0:通電中 1:停電中
    uint8_t torqueSetting[2];       // 設定トルク入力 1/1000(V)
    uint8_t BoomLen[3];             // ブーム長さ 1/1000
    uint8_t BoomKaku1[2];           // ブーム角 1/100
    uint8_t thermometer[2];         // 制御部温度 1/10℃ 符号付き
    uint8_t mainPulse[4];           // 主深度パルス(A/D)
    uint8_t N_WireState[2];         // N無線受信状態
    uint8_t presPower1[3];          // フィード下げ圧力 符号付き 1/1000(MPa)
    uint8_t presPower2[3];          // フィード上げ圧力 符号付き 1/1000(MPa)
    uint8_t BoomOga[3];             // ブーム油圧 1/1000
    uint8_t bumdeg_n[4][2];         // ブーム角1～4 符号付き 1/100度
    uint8_t mjs;                    // 計測一時停止・ホルダ・ステップ
    uint8_t mjsStep[2];             // Mjsステップ数
    uint8_t AutoRam;                // 自動運転
    uint8_t IndexDepth;             // 深度位置
    uint8_t Blow;                   // 打撃回数
    uint8_t RamPhase;               // ラム機自動運転移行
};

// [0x28] 計測データ メンテナンス時 制御部⇒表示部
struct Cmd28 {
    uint8_t sensa;
    uint8_t kusakuspeed[3];         // 掘削速度 1/1000 (m/分)
    uint8_t kusakushindo[3];        // 掘削深度(符号付き) 1/1000(m)
    uint8_t kaitenspeed[2];         // 回転速度 1/100
    uint8_t sekisankaiten[3];       // 積算回転
    uint8_t toruku[3];              // トルク 1/1000(kN・m) 符号なし
    uint8_t atsuinput[3];           // 圧入力 1/1000(kN)
    uint8_t ryuspeed[2];            // 流速・瞬時流量
    uint8_t sekisanryu[2];          // 積算流量(符号なし)
    uint8_t keisyakeizengo[2];      // 傾斜計前後
    uint8_t keisyakeisayu[2];       // 傾斜計左右
    uint8_t torukudansu;            // トルク段数
    uint8_t ogachaku;               // オーガチャック
    uint8_t syoukokakou;            // 上昇・下降
    uint8_t kannyuchi[3];           // 貫入値
    uint8_t shihyochi[3];           // 指標値
    uint8_t ichiX[3];               // 位置X
    uint8_t ichiY[3];               // 位置Y
    uint8_t takasalevel[3];         // 高さレベル
    uint8_t senkai[2];              // 旋回
    uint8_t mgotosekisankaiten[3];  // m毎積算回転
    uint8_t mgotosekisanryu[2];     // m毎積算流量
    uint8_t fExt;                   // 拡張機能のフラグ
    uint8_t message;                // メッセージ
    uint8_t mainPulse[4];           // 主深度パルス(A/D)
    uint8_t assistantPulse[4];      // 補深度パルス(A/D)
    uint8_t subPulse[4];            // 副深度パルス(A/D)
    uint8_t revPulse[4];            // 回転パルス
    uint8_t torqueAD[2];            // トルクA/D
    uint8_t torqueStepAD[2];        // トルク段A/D
    uint8_t torqueStepCoef[2];      // トルク段係数
    uint8_t pressureAD[2];          // 圧入力A/D
    uint8_t flowingSpeedAD[2];      // 流速A/D
    uint8_t clinometerFrontAD[2];   // 傾斜前後A/D
    uint8_t clinometerSideAD[2];    // 傾斜左右A/D
    uint8_t p_condition;            // プリンタ状態
    uint8_t check_height;           // 高さレベル検出
    uint8_t Torque_press[3];        // トルクの圧力
    uint8_t Atsunyu_press[3];       // 圧入力の圧力
    uint8_t suichokukei[2];         // 垂直計
    uint8_t bumlen[3];              // ブーム長 (Sin-Q)
    uint8_t bumdeg[2];              // ブーム角 (Sin-Q)
    uint8_t daisyadeg[2];           // 台車角
    uint8_t bumdeg_n[4][2];         // ブーム角１～４
    uint8_t bumLenAD[2];            // ブーム長A/D (Sin-Q)
    uint8_t bumdegAD[2];            // ブーム角A/D (Sin-Q)
    uint8_t daisyadeg_ad[2];        // 台車角A/D
    uint8_t bumdeg_n_ad[4][2];      // ブーム角ＡＤ１～４
    uint8_t fFlowDetect;            // 流量計検出異常
    uint8_t depthReal[3];           // 実深度 1/1000(m)
    uint8_t ryuspeedHigh;           // 流速(上位バイト)
    uint8_t sekisanryuHigh;         // 積算流量(上位バイト)
    uint8_t ogaDirection;           // オーガ方向 0:停止 1:正転 2:逆転
    uint8_t kaitenspeedHigh;        // 回転速度(上位バイト)
    uint8_t opticalSW;              // 光電SW 0:OFF 1:ON
    uint8_t torque2[3];             // トルク２(符号付き) 1/1000(kN・m)
    uint8_t torque2pres[3];         // トルク２の圧力(符号付き) 1/1000(MPa)
    uint8_t torque2AD[2];           // トルク２のA/D
    uint8_t pres2[3];               // 圧入力２(符号付き) 1/1000(kN)
    uint8_t pres2pres[3];           // 圧入力２の圧力(符号付き) 1/1000(MPa)
    uint8_t pres2AD[2];             // 圧入力２のA/D
    uint8_t chackPres[3];           // チャックの圧力(符号付き) 1/1000(MPa)
    uint8_t chackPresAD[2];         // チャックのA/D
    uint8_t MainDepth[3];           // 主深度値(符号付き) 1/1000(m)
    uint8_t SupDepth[3];            // 補深度値(符号付き) 1/1000(m)
    uint8_t SuBDepth[3];            // 副深度値(符号付き) 1/1000(m)
    uint8_t kajyu[4];               // 荷重 1/1000(kg) 符号付き
    uint8_t kajyuAD[2];             // 荷重のA/D
    uint8_t kamaki;                 // 過巻 0:正常 1:過巻
    uint8_t winch;                  // ウィンチ上下 0:停止 1:上昇 2:下降
    uint8_t SwingAngle[2];          // 揺動角
    uint8_t SwingAngleAd[2];        // 揺動角Ad
    uint8_t presPower1[3];          // 圧力１(符号付) 1/1000(MPa)
    uint8_t presPower2[3];          // 圧力２(符号付) 1/1000(MPa)
    uint8_t BoomOga[3];             // ブーム油圧 1/1000
    uint8_t BoomOgaAd[2];           // ブーム油圧 AD
    uint8_t Boom1LenB[3];           // ブーム長さ１B 1/1000(m) 揺動角有
};

struct Cmd50Dat {
    uint8_t length[3];  // のび長さ
    uint8_t ad[2];      // AD値 符号付き
};

// [0x50] Sin-Q用ブーム長を設定 表示部⇒制御部
struct Cmd50 {
    uint8_t fContinue;  // 0:初め 1:継続
    Cmd50Dat dat[20];
};

struct Cmd51Dat {
    uint8_t angle[3];  // 角度 1/1000(度)
    uint8_t ad[2];     // AD値 符号付き
};

// [0x51] Sin-Q用ブーム角を設定 表示部⇒制御部
struct Cmd51 {
    uint8_t fContinue;  // 0:初め 1:継続
    Cmd51Dat dat[20];
};

// [0x81] 深度情報 制御データベース⇒制御部
struct Cmd81 {
    uint8_t depth[3];
};

// [0x82] 積算回転 制御データベース⇒制御部
struct Cmd82 {
    uint8_t rote[3];
};

// [0x83] 積算流量 制御データベース⇒制御部
struct Cmd83 {
    uint8_t flow[2];
};

// [0x90] 一時停止 制御データベース⇒制御部
struct Cmd90 {
    uint8_t depthe_pause;   // 深度
    uint8_t rote_pause;     // 回転
    uint8_t flow_pause;     // 流量
    uint8_t slant_pause;    // 傾斜
    uint8_t flow2_pause;    // 流量２
    uint8_t reader_pause;   // リーダー
};

// [0xA0] パラメータ変更(1) 制御データベース⇒制御部
struct CmdA0 {
    uint8_t WorkSyu;             // 作業種 0:鋼管 1:柱状 2:リバース 3:BW
    uint8_t CompSyu;             // 圧入力種別 0:無し 1:通常 2:Sin-Q
    uint8_t Flow;                // 流量有無
    uint8_t Slant;               // 傾斜計有無
    uint8_t SpeedCtrl;           // 定速制御有無
    uint8_t DepthSupple;         // 補深度有無
    uint8_t DepthSub;            // 副深度有無
    uint8_t AltitudeLevSyu;      // 高さレベル種類 0:無し 1:基準 2:補正
    uint8_t Circle;              // 旋回有無 0:無し 1:有り
    uint8_t IndexSyu;            // 指標値種類 0:指標１ 1:指標２
    uint8_t PrRpm;               // PR回転数
    uint8_t DepthGoal[3];        // 目標深度 符号付き 1/1000(m)
    uint8_t FlowGoal[2];         // 目標流量 (リットル)
    uint8_t EverySet;            // ｍ毎設定 0:無 1:有
    uint8_t EmptyDig;            // 空堀有無
    uint8_t Wing;                // 羽切り有無
    uint8_t PrickSyu;            // 貫入値種類 0:貫入値１ 1:貫入値２
    uint8_t KugiriSyuM;          // ｍ毎区切り 0:地上 1:杭頭
    uint8_t FlowEmptyAdd;        // 空堀区間流量 0:積算しない 1:積算する
    uint8_t RpmEmptyAdd;         // 空堀区間の回転 0:積算しない 1:積算する
    uint8_t DepthSencer;         // 主深度センサー 0:エンコーダー 1:近接
    uint8_t DirectDetect;        // 回転方向検出 0:無し 1:有(正) 2:有(負)
    uint8_t TorqueSencer;        // トルクセンサー 0:圧力計 1:変流器
    uint8_t Warning[4];          // 警報出力選択１～４
    uint8_t RpmSyu;              // 回転種類 0:無し 1:有り 2:固定値
    uint8_t MesStartZero;        // 計測開始時０クリア
    uint8_t OgaChaku;            // オーガチャック開 0:有り 1:無し
    uint8_t DAselect[6];         // D/A１～４選択
    uint8_t Filler[2];           // 予備
    uint8_t RevCtrl;             // 定回転制御
    uint8_t FlowCtrl;            // 定流量制御
    uint8_t FullAuto;            // フルオート 0:ノーマル 1:フルオート
    uint8_t TorqueOverStop;      // トルク圧超過で停止
    uint8_t CompOverStop;        // 圧入力超過で停止
    uint8_t FlowInput;           // 流量入力 0:ダイレクト 1:無線
    uint8_t DepthValueF;         // 深度の値 0:通常 1:最大値
    uint8_t FlowCheck;           // 流量確認 0:無 1:光電管ON 2:光電管OFF
    uint8_t rpmInSelect;         // 回転方向入力選択
    uint8_t rpmhoukou;           // 回転方向
    uint8_t compsencerKind;      // 圧入力センサー種類
    uint8_t pgachakuKind;        // オーガチャック開の入力種類
    uint8_t supDEpthSencer;      // 補深度センサー 0:エンコーダ 1:ポテンショ
    uint8_t kajyuSencer;         // 荷重センサー 0:なし 1:ブリッジ 2:エアー圧力
    uint8_t kamaki;              // 過巻 0:ON 1:OFF
    uint8_t winchSencer;         // ウィンチセンサー 0:なし 1:エンコーダーch2
    uint8_t winchMode;           // ウィンチモード 0:正 1:逆
    uint8_t flow2;               // 流量２ 0:なし 1:あり
    uint8_t DA[6];               // D/A1 - D/A5 機能選択
    uint8_t filler[2];           // 予備
    uint8_t readHight;           // リーダー高さ 0:なし 1:あり
    uint8_t stepCtrl;            // ステップ制御 0:なし 1:あり
    uint8_t fAutoDrive;          // 自動運転 0:なし 1:あり
    uint8_t depthcontrol;        // 深度制御 0:なし 1:あり
    uint8_t body_float;          // 車体浮き検出 0:無 1:超音波
    uint8_t AugerChuckPressure;  // オーガチャック圧 0:無 1:5v
    uint8_t fUPS;                // 0:UPS無し 1:UPS付き
    uint8_t settingTorque;       // 設定トルク
    uint8_t presPowerSel1;       // 圧力１選択 0:無し 1:P2
    uint8_t presPowerSel2;       // 圧力２選択 0:無し 1:P4
    uint8_t thermometer;         // 温度計 0:無し 1:有
    uint8_t totalFlowSpeed;      // 流速平均 0:無し 1~100
    uint8_t N_WirelessDpeht;     // N無線 主深度 0:無し 1:有
    uint8_t BoomOga;             // ブーム油圧 0:無し 1:有
    uint8_t RoteConV;            // 回転制御電圧 0:無し 1:有
    uint8_t mjs;                 // mjs工法 0:無し 1:有
    uint8_t fDepthMedian;        // 深度中央値化 0:無 1:有
    uint8_t DepthMedianValue;    // 深度中央値個数
};

// [0xA1] パラメータ変更(2) 制御データベース⇒制御部
struct CmdA1 {
    uint8_t DepthParan[3];       // 主深度係数
    uint8_t SupDepthParam[3];    // 補深度係数
    uint8_t DupDepthParan[3];    // 副深度係数
    uint8_t RevParam[3];         // 回転係数
    uint8_t TorqueParam[3];      // トルク係数
    uint8_t TorqueMask[3];       // トルクマスク
    uint8_t TorqueStep;          // トルク段数
    uint8_t TorqueADparam[3];    // トルクA/D値係数
    uint8_t TorqueOffset[3];     // トルクA/Dオフセット
    uint8_t Gear[5][2];          // 1-5段の速係数
    uint8_t CompInParam[3];      // 圧入力係数
    uint8_t CompInMask[3];       // 圧入力マスク
    uint8_t CompInADparam[3];    // 圧入力A/D値係数
    uint8_t CompInADoffset[3];   // 圧入力A/Dオフセット
    uint8_t FlowParam[2];        // 流速係数
    uint8_t FlowADoffset[2];     // 流速ADオフセット
    uint8_t FlowMask[2];         // 流速マスク
    uint8_t CircleParam[3];      // 旋回係数
    uint8_t fCompInUp;           // 上昇時圧入力をOFF
    uint8_t TorqueWarning[5][3]; // トルク警報値1-5
    uint8_t HigthAve;            // 高さレベル平均回数
    uint8_t TorqueUpLimit[3];    // トルク上限値
    uint8_t CompInUpLimit[3];    // 圧入力上限値
    uint8_t wirelessID[4];       // 無線ID(符号付)
    uint8_t TorqueParam2[3];     // トルク係数2(符号付)
    uint8_t TorqueMask2[3];      // トルクマスク2(符号付)
    uint8_t TorqueADparam2[3];   // トルクA/D値係数2(符号付)
    uint8_t TorqueOffset2[3];    // トルクA/Dオフセット2(符号付)
    uint8_t CompInParam2[3];     // 圧入力係数2(符号付)
    uint8_t CompInMask2[3];      // 圧入力マスク2(符号付)
    uint8_t CompInADparam2[3];   // 圧入力A/D値係数2(符号付)
    uint8_t CompInADoffset2[3];  // 圧入力A/Dオフセット2(符号付)
    uint8_t chkOpen[3];          // チャック開の設定値(符号付)
    uint8_t chkOpenADparam[3];   // チャック開のA/D係数(符号付)
    uint8_t chkOpenOffset[3];    // チャック開のA/Dオフセット(符号付)
    uint8_t trqOffset1[3];       // トルクオフセット1(符号付)
    uint8_t trqOffset2[3];       // トルクオフセット2(符号付)
    uint8_t presOffset1[3];      // 圧入力オフセット1(符号付)
    uint8_t presOffset2[3];      // 圧入力オフセット2(符号付)
    uint8_t kajyuParam[4];       // 荷重係数(符号付)
    uint8_t kajyuMask[4];        // 荷重マスク(符号付)
    uint8_t kajyuADparam[3];     // 荷重A/D係数(符号付)
    uint8_t kajyuADoffset[3];    // 荷重A/Dオフセット(符号付)
    uint8_t flowLimit[2];        // 流量上限以上ゼロ
    uint8_t Gear02[3][2];        // 6-8段の速係数
    uint8_t ultrasoundSyatai[3]; // 車体浮き係数(符号付) 1/100000
};

// [0xA7] 定回転数設定 制御データベース⇒制御部
struct CmdRevSettingDef {
    uint8_t DepthTarget[3];       // 目標深度
    uint8_t SpaceDig[3];          // 空堀長
    uint8_t fControl;             // 制御有無
    uint8_t RevSetUnderM[3];      // 設定回転（下）
    uint8_t RevSetOverM[3];       // 設定回転（上）
    uint8_t RevTarget[3];         // 目標回転
    uint8_t WingCutUp;            // 羽切り上昇
    uint8_t WingCutDown;          // 羽切り下降
    uint8_t fAutoStop;            // 自動停止
    uint8_t fAutoStopIncrease[3]; // 自動停止（上昇）
    uint8_t fAutoStopLowering[3]; // 自動停止（下降）
};

// [0xAA] 制御部モード 表示部⇒制御部
struct CmdAA {
    uint8_t control_mode;
};

// [0xAB] 建柱車用設定 制御データベース⇒制御部
struct CmdAB {
    uint8_t kihonBoomLen[3];      // 基本ブーム長 1/1000(m)
    uint8_t hojyoJibuLen[3];      // 補助ジブ長 1/1000(m)
    uint8_t boomLenParam[3];      // ブーム長係数 1/100000
    uint8_t boomLenOffset[3];     // ブーム長オフセット（符号付）
    uint8_t boomKakuParam[3];     // ブーム角係数 1/100000
    uint8_t bommKakuOffset[3];    // ブーム角オフセット（符号付）
    uint8_t suichokuParam[3];     // 垂直計係数
    uint8_t suichokuOffset[3];    // 垂直計オフセット（符号付）
    uint8_t fUkiUp;               // 浮き上がり補正有無 0:無 1:有
    uint8_t UkiUpX[2];            // 浮き上がり補正X 1(mm)
    uint8_t UkiUpY[2];            // 浮き上がり補正Y 1(mm)
    uint8_t fTawami;              // たわみ補正有無 0:無 1:補正値 2:0～8m設定 3:任意設定
    uint8_t tawami[2];            // たわみ補正 1(m)
    uint8_t MaxDepthSpeed[3];     // 最大掘削速度 1/1000(m/分)
    uint8_t MaxRoteSpeed[3];      // 最大回転速度 1/1000(rpm)
    uint8_t boomLenTeihi[3];      // ブーム長抵抗比 1/1000
    uint8_t boomKakuTeihi[3];     // ブーム角抵抗比 1/1000
    uint8_t daisyaKakuParam[3];   // 台車角係数 1/100000
    uint8_t tawamiHoseiNum;       // たわみ補正設定数 0～8
    uint8_t tawamiHosei[9][2];    // たわみ補正０～８
    uint8_t boomMode;             // ブーム長設定モード
    uint8_t boomLen[4][2];        // ブーム長０,２,４,６（符号付）
    uint8_t boomLenMaxLen[3];     // ブーム長max長さ（符号付）
    uint8_t boomLenMax[2];        // ブーム長max（符号付）
    uint8_t boomKaku[5][2];       // ブーム角０,２０,４０,６０,８０（符号付）
    uint8_t suichokuStartLen[3];  // 垂直補正開始ブーム長 1/1000(m)
    uint8_t suichokuStartKaku[2]; // 垂直補正開始ブーム角 1/100(度)
    uint8_t suichokuEndLen[3];    // 垂直補正終了ブーム長 1/1000(m)
    uint8_t suichokuEndKaku[2];   // 垂直補正終了ブーム角 1/100(度)
    uint8_t suichokuHosei[2];     // 垂直補正値 1(mm)
    uint8_t cylinderX[3];         // シリンダーX支点 1/1000(m)
    uint8_t cylinderY[3];         // シリンダーY支点 1/1000(m)
    uint8_t cylinderKaku[5][2];   // シリンダー角０,２０,４０,６０,８０（符号付）
    uint8_t boomWait[3];          // ブーム自重 1/1000(kg)
    uint8_t ogaWait[3];           // オーガ自重 1/1000(kg)
    uint8_t cylinderInPai[3];     // シリンダー内径 1/1000(mm)
    uint8_t cylinderOutPai[3];    // シリンダー軸径 1/1000(mm)
    uint8_t slantFRwarning[2];    // 前後傾斜計警報 1/10(cm)
    uint8_t boomSettingMode;      // ブーム角設定モード
    uint8_t boomLenAwaseLen[3];   // ブーム長合わせ（長）1/1000(m)
    uint8_t boomLenAwaseAD[2];    // ブーム長合わせ（A/D）
    uint8_t boomKakuAwaseKaku[3]; // ブーム角合わせ（角）1/1000(度)
    uint8_t boomKakuAwaseAD[2];   // ブーム角合わせ（A/D）
};

// [0xAE] データ送信間隔 表示部⇒制御部
struct CmdAE {
    uint8_t interval[2];
};

// [0xC1] バージョン要求の応答
struct CmdC1 {
    uint8_t ver_contorol;  // 制御部バージョン
};

// 送信用の生パケット。チェックサムは data の直後に書き込む
struct SendData {
    uint8_t head[4];       // 00 FF FF FF
    uint8_t version;       // 0x12
    uint8_t identifier;    // コマンド
    uint8_t len;           // スタッフィング後のデータ長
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


namespace {

constexpr const char* kDefaultDevice = "/dev/ttyUSB0";
constexpr int kDefaultBaud = 9600;  // CBR_9600
constexpr int kPollTimeoutMs = 100;

std::mutex g_console_mutex;
std::atomic<bool> g_running{true};

void printLine(const std::string& text) {
    std::lock_guard<std::mutex> lock(g_console_mutex);
    std::cout << text << std::endl;
}

void printError(const std::string& text) {
    std::lock_guard<std::mutex> lock(g_console_mutex);
    std::cerr << text << std::endl;
}

void onSignal(int) { g_running.store(false); }

speed_t toBaudFlag(int baud) {
    switch (baud) {
        case 9600:
            return B9600;
        case 19200:
            return B19200;
        case 38400:
            return B38400;
        case 57600:
            return B57600;
        case 115200:
            return B115200;
        case 230400:
            return B230400;
        default:
            return 0;
    }
}

bool startsWith(const std::string& value, const char* prefix) {
    return value.rfind(prefix, 0) == 0;
}

bool deviceExists(const std::string& path) {
    return access(path.c_str(), F_OK) == 0;
}

std::vector<std::string> listSerialDevices() {
    std::vector<std::string> devices;
    const char* aliases[] = {"/dev/serial0", "/dev/serial1"};
    for (const char* alias : aliases) {
        if (deviceExists(alias)) {
            devices.emplace_back(alias);
        }
    }

    DIR* dir = opendir("/dev");
    if (dir == nullptr) {
        return devices;
    }
    while (dirent* entry = readdir(dir)) {
        const std::string name = entry->d_name;
        if (startsWith(name, "ttyUSB") || startsWith(name, "ttyACM") ||
            startsWith(name, "ttyAMA") || startsWith(name, "ttyS")) {
            devices.emplace_back("/dev/" + name);
        }
    }
    closedir(dir);
    return devices;
}

// ラズパイのシリアルポートを開閉し、バイト列を送受信する
class SerialPort {
public:
    SerialPort() = default;
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;
    ~SerialPort() { close(); }

    // デバイスを開き、9600 8N1・CTSフロー制御なしに設定する
    bool open(const std::string& device, int baud) {
        close();
        const speed_t speed = toBaudFlag(baud);
        if (speed == 0) {
            printError("未対応のボーレートです: " + std::to_string(baud));
            return false;
        }

        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            printError("ポートを開けません: " + device + " (" + std::strerror(errno) + ")");
            if (errno == EACCES) {
                printError("権限がありません。dialout グループへ追加してください:");
                printError("  sudo usermod -aG dialout $USER");
            }
            return false;
        }

        termios tty{};
        if (tcgetattr(fd_, &tty) != 0) {
            printError("現在の通信設定を取得できません: " + std::string(std::strerror(errno)));
            close();
            return false;
        }

        // Windows DCB と同じ設定
        //   ByteSize = 8
        //   BaudRate = CBR_9600（引数で変更可）
        //   fParity = 0, Parity = NOPARITY
        //   StopBits = ONESTOPBIT
        //   fOutxCtsFlow = FALSE
        cfmakeraw(&tty);
        cfsetispeed(&tty, speed);
        cfsetospeed(&tty, speed);
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;       // ByteSize = 8
        tty.c_cflag &= ~PARENB;   // fParity = 0, Parity = NOPARITY
        tty.c_cflag &= ~CSTOPB;   // StopBits = ONESTOPBIT
        tty.c_cflag &= ~CRTSCTS;  // fOutxCtsFlow = FALSE
        tty.c_iflag &= ~(IXON | IXOFF | IXANY | INPCK | PARMRK);
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 1;

        if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
            printError("通信設定に失敗しました: " + std::string(std::strerror(errno)));
            close();
            return false;
        }

        tcflush(fd_, TCIOFLUSH);

        // USB-シリアルや一部の相手機器は DTR/RTS が立っていないと受信しない
        int modem = 0;
        if (ioctl(fd_, TIOCMGET, &modem) == 0) {
            modem |= TIOCM_DTR | TIOCM_RTS;
            ioctl(fd_, TIOCMSET, &modem);
        }

        const int flags = fcntl(fd_, F_GETFL, 0);
        if (flags >= 0) {
            fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);
        }

        device_ = device;
        baud_ = baud;
        return true;
    }

    void close() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    bool isOpen() const { return fd_ >= 0; }
    const std::string& device() const { return device_; }
    int baud() const { return baud_; }

    // パケットを最後まで書き込む
    bool writeBytes(const std::vector<uint8_t>& data) {
        if (!isOpen()) {
            return false;
        }
        std::size_t offset = 0;
        while (offset < data.size()) {
            const ssize_t written = ::write(fd_, data.data() + offset, data.size() - offset);
            if (written < 0) {
                if (errno == EINTR) {
                    continue;
                }
                printError("送信に失敗しました: " + std::string(std::strerror(errno)));
                return false;
            }
            if (written == 0) {
                printError("送信が0バイトで止まりました。");
                return false;
            }
            offset += static_cast<std::size_t>(written);
        }
        // カーネルの送信バッファが空になるまで待ち、実際に線へ出す
        if (tcdrain(fd_) != 0) {
            printError("送信完了待ちに失敗しました: " + std::string(std::strerror(errno)));
            return false;
        }
        return true;
    }

    // 受信データを返す。タイムアウト時は空。切断時は false
    bool readSome(std::vector<uint8_t>& out) {
        out.clear();
        if (!isOpen()) {
            return false;
        }

        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, kPollTimeoutMs);
        if (ready < 0) {
            if (errno == EINTR) {
                return true;
            }
            printError("受信待ちに失敗しました: " + std::string(std::strerror(errno)));
            return false;
        }
        if (ready == 0) {
            return true;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            printError("シリアルポートが切断されました。");
            return false;
        }

        uint8_t buffer[256];
        const ssize_t n = ::read(fd_, buffer, sizeof(buffer));
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN) {
                return true;
            }
            printError("受信に失敗しました: " + std::string(std::strerror(errno)));
            return false;
        }
        if (n > 0) {
            out.assign(buffer, buffer + n);
        }
        return true;
    }

private:
    int fd_ = -1;
    std::string device_;
    int baud_ = kDefaultBaud;
};

// 制御部プロトコルの送受信。Python の SerialComm と同じコマンドを扱う
class SerialComm {
public:
    explicit SerialComm(SerialPort& serial) : serial_(serial) {}

    // ヘッダとチェックサムを付けて1コマンド送る。
    // チェックサムはデータの直後の1バイト。構造体の隙間に書かない。
    bool sendCommand(uint8_t identifier, const uint8_t* payload, uint8_t length) {
        std::vector<uint8_t> stuffed;
        stuffed.reserve(static_cast<std::size_t>(length) * 2);
        for (uint8_t i = 0; i < length; ++i) {
            const uint8_t value = (payload != nullptr) ? payload[i] : 0;
            stuffed.push_back(value);
            if (value == 0xFF) {
                stuffed.push_back(0x00);
            }
        }

        std::vector<uint8_t> bytes;
        bytes.reserve(stuffed.size() + 8);
        bytes.push_back(0x00);
        bytes.push_back(0xFF);
        bytes.push_back(0xFF);
        bytes.push_back(0xFF);
        bytes.push_back(kCmdVersion);
        bytes.push_back(identifier);
        bytes.push_back(static_cast<uint8_t>(stuffed.size() & 0xFF));
        bytes.insert(bytes.end(), stuffed.begin(), stuffed.end());

        uint8_t checksum = 0;
        for (std::size_t i = 4; i < bytes.size(); ++i) {
            checksum = static_cast<uint8_t>(checksum + bytes[i]);
        }
        bytes.push_back(checksum);

        if (!serial_.writeBytes(bytes)) {
            return false;
        }
        printLine("[TX] " + std::to_string(bytes.size()) + " bytes " +
                  toHex(bytes.data(), bytes.size()));
        return true;
    }

    template <typename T>
    bool sendStruct(uint8_t identifier, const T& payload) {
        return sendCommand(identifier, reinterpret_cast<const uint8_t*>(&payload),
                           static_cast<uint8_t>(sizeof(T)));
    }

    // [0x50] Sin-Q用ブーム長を設定 制御データベース⇒制御部
    bool send0x50(const ParamBoomTable& data) {
        Cmd50 cmd{};
        fillCmd50(cmd, data);
        return sendStruct(0x50, cmd);
    }

    // [0x51] Sin-Q用ブーム角を設定 制御データベース⇒制御部
    bool send0x51(const ParamBoomTable& data) {
        Cmd51 cmd{};
        fillCmd51(cmd, data);
        return sendStruct(0x51, cmd);
    }

    // [0x70] 計測開始 制御データベース⇒制御部
    bool send0x70() { return sendCommand(0x70, nullptr, 0); }
    // [0x71] 計測終了 制御データベース⇒制御部
    bool send0x71() { return sendCommand(0x71, nullptr, 0); }
    // [0x80] 積算値クリア 制御データベース⇒制御部
    bool send0x80() { return sendCommand(0x80, nullptr, 0); }

    // [0x81] 深度情報 制御データベース⇒制御部
    bool send0x81(int depth) {
        Cmd81 cmd{};
        storeUint(cmd.depth, depth);
        return sendStruct(0x81, cmd);
    }

    // [0x82] 積算回転 制御データベース⇒制御部
    bool send0x82(int rote) {
        Cmd82 cmd{};
        storeUint(cmd.rote, rote);
        return sendStruct(0x82, cmd);
    }

    // [0x83] 積算流量 制御データベース⇒制御部
    bool send0x83(int flow) {
        Cmd83 cmd{};
        storeUint(cmd.flow, flow);
        return sendStruct(0x83, cmd);
    }

    // [0x84] 傾斜計を０にする 制御データベース⇒制御部
    bool send0x84() { return sendCommand(0x84, nullptr, 0); }
    // [0x87] 傾斜計を調整モードにする 制御データベース⇒制御部
    bool send0x87() { return sendCommand(0x87, nullptr, 0); }
    // [0x88] 傾斜計を調整モードOFFにする 制御データベース⇒制御部
    bool send0x88() { return sendCommand(0x88, nullptr, 0); }
    // [0x8E] 垂直計を０にする 制御データベース⇒制御部
    bool send0x8E() { return sendCommand(0x8E, nullptr, 0); }

    // [0x90] 一時停止 制御データベース⇒制御部
    bool send0x90(int depthe_pause, int rote_pause, int flow_pause, int slant_pause,
                  int flow2_pause, int reader_pause) {
        Cmd90 cmd{};
        cmd.depthe_pause = static_cast<uint8_t>(depthe_pause);
        cmd.rote_pause = static_cast<uint8_t>(rote_pause);
        cmd.flow_pause = static_cast<uint8_t>(flow_pause);
        cmd.slant_pause = static_cast<uint8_t>(slant_pause);
        cmd.flow2_pause = static_cast<uint8_t>(flow2_pause);
        cmd.reader_pause = static_cast<uint8_t>(reader_pause);
        return sendStruct(0x90, cmd);
    }

    // [0x91] 一時停止解除 制御データベース⇒制御部
    bool send0x91() { return sendCommand(0x91, nullptr, 0); }
    // [0x92] データを通常送信モードへ切替える 制御データベース⇒制御部
    bool send0x92() { return sendCommand(0x92, nullptr, 0); }
    // [0x93] データをメンテナンスモードへ切替える 制御データベース⇒制御部
    bool send0x93() { return sendCommand(0x93, nullptr, 0); }

    // [0xA0] パラメータ変更(1) 制御データベース⇒制御部
    bool send0xA0(const ParamA0& data) {
        CmdA0 cmd{};
        fillCmdA0(cmd, data);
        return sendStruct(0xA0, cmd);
    }

    // [0xA1] パラメータ変更(2) 制御データベース⇒制御部
    bool send0xA1(const ParamA1& data) {
        CmdA1 cmd{};
        fillCmdA1(cmd, data);
        return sendStruct(0xA1, cmd);
    }

    // [0xA7] 定回転数設定 制御データベース⇒制御部
    bool send0xA7(int depth_target_mm, int space_dig_mm, int mrev, int kairyo_len_mm,
                  int wing_cut_up, int wing_cut_down) {
        CmdRevSettingDef cmd{};
        fillCmdA7(cmd, depth_target_mm, space_dig_mm, mrev, kairyo_len_mm, wing_cut_up,
                  wing_cut_down);
        return sendStruct(0xA7, cmd);
    }

    // [0xAA] 制御部モード 制御データベース⇒制御部
    bool send0xAA(int control_mode) {
        CmdAA cmd{};
        cmd.control_mode = static_cast<uint8_t>(control_mode);
        return sendStruct(0xAA, cmd);
    }

    // [0xAB] 建柱車用設定 制御データベース⇒制御部
    bool send0xAB(const ParamAB& data) {
        CmdAB cmd{};
        fillCmdAB(cmd, data);
        return sendStruct(0xAB, cmd);
    }

    // [0xAE] データ送信間隔 制御データベース⇒制御部
    bool send0xAE(int interval) {
        CmdAE cmd{};
        storeUint(cmd.interval, interval);
        return sendStruct(0xAE, cmd);
    }

    // [0xC1] バージョン要求 制御データベース⇒制御部
    bool send0xC1() { return sendCommand(0xC1, nullptr, 0); }

    // 受信バイトをためて、揃ったパケットを取り出す
    void onBytes(const std::vector<uint8_t>& chunk) {
        if (!chunk.empty()) {
            // パケット判定の前に生データを出す。ここが出なければ回線にバイトが来ていない
            const std::size_t shown = std::min(chunk.size(), static_cast<std::size_t>(64));
            printLine("[RAW] " + toHex(chunk.data(), shown));
        }
        buf_.insert(buf_.end(), chunk.begin(), chunk.end());
        Packet packet;
        while (takePacket(buf_, packet)) {
            handlePacket(packet);
        }
    }

private:
    // 識別子ごとに計測データやバージョン応答を表示する
    void handlePacket(const Packet& packet) {
        std::ostringstream oss;
        oss << "[RX] id=0x" << std::hex << static_cast<int>(packet.identifier) << std::dec
            << " len=" << packet.payload.size();
        printLine(oss.str());

        if (packet.identifier == 0x20 && packet.payload.size() >= sizeof(Cmd20)) {
            Cmd20 cmd{};
            std::memcpy(&cmd, packet.payload.data(), sizeof(Cmd20));
            printLine(formatCmd20(cmd));
            return;
        }
        if (packet.identifier == 0x28 && packet.payload.size() >= sizeof(Cmd28)) {
            Cmd28 cmd{};
            std::memcpy(&cmd, packet.payload.data(), sizeof(Cmd28));
            printLine(formatCmd28(cmd));
            return;
        }
        if (packet.identifier == 0xC1 && packet.payload.size() >= sizeof(CmdC1)) {
            printLine("[0xC1] version=" + std::to_string(packet.payload[0]));
            return;
        }
        if (!packet.payload.empty()) {
            printLine("      " + toHex(packet.payload.data(), packet.payload.size()));
        }
    }

    SerialPort& serial_;
    std::vector<uint8_t> buf_;
};

// 別スレッドでシリアル受信を続ける
void receiveLoop(SerialPort& serial, SerialComm& comm) {
    while (g_running.load()) {
        std::vector<uint8_t> chunk;
        if (!serial.readSome(chunk)) {
            g_running.store(false);
            break;
        }
        if (!chunk.empty()) {
            comm.onBytes(chunk);
        }
    }
}

void printUsage(const char* exe) {
    std::cout << "使い方:\n"
              << "  " << exe << "                         /dev/ttyUSB0 に 9600 8N1 で接続\n"
              << "  " << exe << " --list                  シリアルデバイス一覧\n"
              << "  " << exe << " /dev/ttyUSB0 9600       デバイスとボーレートを指定して接続\n"
              << "\n"
              << "接続後のコマンド:\n"
              << "  c1          バージョン要求\n"
              << "  70 / 71     計測開始 / 計測終了\n"
              << "  80          積算値クリア\n"
              << "  92 / 93     通常モード / メンテナンスモード\n"
              << "  ae 100      データ送信間隔\n"
              << "  aa 0        制御部モード\n"
              << "  a0 / a1     パラメータ変更\n"
              << "  help        コマンド一覧\n"
              << "  /quit       終了\n";
}

void printAvailableDevices() {
    const auto devices = listSerialDevices();
    if (devices.empty()) {
        std::cout << "利用可能なシリアルデバイスはありません。\n";
        return;
    }
    std::cout << "利用可能なシリアルデバイス:\n";
    for (const auto& device : devices) {
        std::cout << "  " << device << "\n";
    }
}

void printHelp() {
    printLine("c1 70 71 80 84 87 88 8e 91 92 93 a0 a1 ab ae <間隔> aa <モード> /quit");
}

// キーボード入力をコマンドとして送る。終了なら false
bool handleCommand(SerialComm& comm, const std::string& line) {
    std::istringstream iss(line);
    std::string cmd;
    iss >> cmd;
    if (cmd.empty()) {
        return true;
    }
    if (cmd == "/quit" || cmd == "/exit" || cmd == "quit") {
        return false;
    }
    if (cmd == "help" || cmd == "/help") {
        printHelp();
        return true;
    }
    if (cmd == "c1" || cmd == "C1") {
        comm.send0xC1();
        return true;
    }
    if (cmd == "70") {
        comm.send0x70();
        return true;
    }
    if (cmd == "71") {
        comm.send0x71();
        return true;
    }
    if (cmd == "80") {
        comm.send0x80();
        return true;
    }
    if (cmd == "84") {
        comm.send0x84();
        return true;
    }
    if (cmd == "87") {
        comm.send0x87();
        return true;
    }
    if (cmd == "88") {
        comm.send0x88();
        return true;
    }
    if (cmd == "8e" || cmd == "8E") {
        comm.send0x8E();
        return true;
    }
    if (cmd == "91") {
        comm.send0x91();
        return true;
    }
    if (cmd == "92") {
        comm.send0x92();
        return true;
    }
    if (cmd == "93") {
        comm.send0x93();
        return true;
    }
    if (cmd == "a0" || cmd == "A0") {
        comm.send0xA0(ParamA0{});
        return true;
    }
    if (cmd == "a1" || cmd == "A1") {
        comm.send0xA1(ParamA1{});
        return true;
    }
    if (cmd == "ab" || cmd == "AB") {
        comm.send0xAB(ParamAB{});
        return true;
    }
    if (cmd == "ae" || cmd == "AE") {
        int interval = 100;
        iss >> interval;
        comm.send0xAE(interval);
        return true;
    }
    if (cmd == "aa" || cmd == "AA") {
        int mode = 0;
        iss >> mode;
        comm.send0xAA(mode);
        return true;
    }

    printError("不明なコマンドです。help を入力してください。");
    return true;
}

}  // namespace

int main(int argc, char* argv[]) {
    // Ctrl+C で受信ループを止める
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    if (argc >= 2) {
        const std::string arg1 = argv[1];
        if (arg1 == "-h" || arg1 == "--help") {
            printUsage(argv[0]);
            return 0;
        }
        if (arg1 == "--list" || arg1 == "-l") {
            printAvailableDevices();
            return 0;
        }
    }

    int baud = kDefaultBaud;
    if (argc >= 3) {
        baud = std::atoi(argv[2]);
        if (baud <= 0) {
            printError("ボーレートが不正です。");
            return 1;
        }
    }

    const std::string device = (argc >= 2) ? argv[1] : kDefaultDevice;
    SerialPort serial;
    if (!serial.open(device, baud)) {
        printAvailableDevices();
        return 1;
    }

    SerialComm comm(serial);
    printLine("接続しました: " + serial.device() + "  " + std::to_string(serial.baud()) + " 8N1");
    printLine("受信バイトは [RAW] と出ます。出ないときは配線、GND、デバイス名を確認してください。");
    printLine("終了は /quit");

    // 受信は別スレッド、送信とキー入力はメインスレッド
    std::thread receiver(receiveLoop, std::ref(serial), std::ref(comm));
    // 制御部へバージョン要求だけ送る。計測開始(0x70)は送らない
    comm.send0xC1();

    std::string line;
    while (g_running.load()) {
        pollfd pfd{};
        pfd.fd = STDIN_FILENO;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, kPollTimeoutMs);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (ready == 0) {
            continue;
        }
        if (!std::getline(std::cin, line)) {
            break;
        }
        if (!handleCommand(comm, line)) {
            break;
        }
    }

    g_running.store(false);
    if (receiver.joinable()) {
        receiver.join();
    }
    serial.close();
    printLine("切断しました。");
    return 0;
}

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <sstream>

// 値を上位バイトから格納する。負数は2の補数になる。
void storeUint(uint8_t* buf, std::size_t size, int64_t value) {
    const uint64_t bits = static_cast<uint64_t>(value);
    for (std::size_t i = 0; i < size; ++i) {
        const std::size_t shift = (size - 1 - i) * 8;
        buf[i] = static_cast<uint8_t>((bits >> shift) & 0xFF);
    }
}

// 受信バイト列を上位バイトから数値にする。unsigned_value=false のとき先頭バイトを符号付きにする。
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

// ヘッダ、版数、識別子、データ長を格納する。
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

// 0xFF の直後に 0x00 を足し、チェックサムを書いて送信バイト数を返す。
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

// 受信バッファから1パケット取り出す。足りなければ false。揃った分は buf から消す。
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
            const std::size_t shown = std::min(buf.size(), static_cast<std::size_t>(16));
            std::cerr << "[CSUM] チェックサム不一致 "
                      << toHex(buf.data(), shown) << std::endl;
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

// [0xA1] パラメータ変更(2)の初期値を入れる。係数は 1/100 や 1/1000 に換算する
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

// [0xAB] 建柱車用設定の初期値を入れる。長さは 1/1000、角度は 1/100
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

// [0x50] Sin-Q用ブーム長テーブル。未設定のADは -9999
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

// [0x51] Sin-Q用ブーム角テーブル。未設定のADは -9999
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

// [0xA7] 定回転数設定。目標回転は m毎回転 × 改良長 / 100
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
