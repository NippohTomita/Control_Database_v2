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

#include <arpa/inet.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <fstream>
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
    uint8_t sensa;                  // センサ状態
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
    uint8_t sensa;                  // センサ状態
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

// [0x50] の1点分。のび長さと対応する AD 値
struct Cmd50Dat {
    uint8_t length[3];  // のび長さ
    uint8_t ad[2];      // AD値 符号付き
};

// [0x50] Sin-Q用ブーム長を設定 表示部⇒制御部
struct Cmd50 {
    uint8_t fContinue;  // 0:初め 1:継続
    Cmd50Dat dat[20];   // ブーム長テーブル 最大20点
};

// [0x51] の1点分。角度と対応する AD 値
struct Cmd51Dat {
    uint8_t angle[3];  // 角度 1/1000(度)
    uint8_t ad[2];     // AD値 符号付き
};

// [0x51] Sin-Q用ブーム角を設定 表示部⇒制御部
struct Cmd51 {
    uint8_t fContinue;  // 0:初め 1:継続
    Cmd51Dat dat[20];   // ブーム角テーブル 最大20点
};

// [0x81] 深度情報 制御データベース⇒制御部
struct Cmd81 {
    uint8_t depth[3];  // 深度
};

// [0x82] 積算回転 制御データベース⇒制御部
struct Cmd82 {
    uint8_t rote[3];  // 積算回転
};

// [0x83] 積算流量 制御データベース⇒制御部
struct Cmd83 {
    uint8_t flow[2];  // 積算流量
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
    uint8_t control_mode;  // 制御部モード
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
    uint8_t interval[2];  // データ送信間隔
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
    uint8_t data[kCmdDataSize];  // データ部
};

#pragma pack(pop)

// 受信した1パケット。payload はスタッフィング解除後のデータ
struct Packet {
    uint8_t identifier = 0;       // コマンド識別子
    std::vector<uint8_t> payload; // データ部
};

// [0xA0] 送信用の設定値。fillCmdA0 で CmdA0 に変換する
struct ParamA0 {
    int work_syu = 0;         // 作業種
    int pressure_kind = 1;    // 圧入力種別
    int kara_flow = 0;        // 空堀区間流量の積算有無
    int kara_rote = 0;        // 空堀区間回転の積算有無
    int torque_sencer = 0;    // トルクセンサー種類
    int pressure_sencer = 0;  // 圧入力センサー種類
};

// [0xA1] 送信用の係数。fillCmdA1 で CmdA1 に変換する
struct ParamA1 {
    double rotation_coefficient = 1.0;    // 回転係数
    double torque_coefficient = 1.0;      // トルク係数
    double torque_mask = 0.0;             // トルクマスク
    int torque_effective_speed = 1;       // トルク段数
    double torque_ad_coefficient = 1.0;   // トルクA/D値係数
    int torque_ad_offset = 0;             // トルクA/Dオフセット
    double torque_1_speed = 1.0;          // 1段の速係数
    double torque_2_speed = 1.0;          // 2段の速係数
    double torque_3_speed = 1.0;          // 3段の速係数
    double torque_4_speed = 1.0;          // 4段の速係数
    double torque_5_speed = 1.0;          // 5段の速係数
    double torque_6_speed = 1.0;          // 6段の速係数
    double torque_7_speed = 1.0;          // 7段の速係数
    double torque_8_speed = 1.0;          // 8段の速係数
    double press_coefficient = 1.0;       // 圧入力係数
    double press_mask = 0.0;              // 圧入力マスク
    double presse_ad_coefficient = 1.0;   // 圧入力A/D値係数
    int press_ad_offset = 0;              // 圧入力A/Dオフセット
    double flow_coefficient = 1.0;        // 流速係数
    double flow_mask = 0.0;               // 流速マスク
    double max_torque = 100.0;            // トルク上限値
};

// [0xAB] 送信用の建柱車設定。fillCmdAB で CmdAB に変換する
struct ParamAB {
    double basic_boom_len = 0.0;         // 基本ブーム長 (m)
    double auxiliary_jib_len = 0.0;      // 補助ジブ長 (m)
    double max_depth_speed = 1.0;        // 最大掘削速度 (m/分)
    double max_rpm_speed = 1.0;          // 最大回転速度 (rpm)
    double cirin_x = 0.0;                // シリンダーX支点 (m)
    double cirin_y = 0.0;                // シリンダーY支点 (m)
    double cirin_00 = 0.0;               // シリンダー角 0度
    double cirin_20 = 0.0;               // シリンダー角 20度
    double cirin_40 = 0.0;               // シリンダー角 40度
    double cirin_60 = 0.0;               // シリンダー角 60度
    double cirin_80 = 0.0;               // シリンダー角 80度
    double boom_weight = 0.0;            // ブーム自重 (kg)
    double oga_weight = 0.0;             // オーガ自重 (kg)
    double cirin_Inner = 0.0;            // シリンダー内径 (mm)
    double cirin_outer = 0.0;            // シリンダー軸径 (mm)
    double boom_len_matching = 0.0;      // ブーム長合わせ（長）(m)
    double boom_len_ad_matching = 0.0;   // ブーム長合わせ（A/D）
    double boom_angle_matching = 0.0;    // ブーム角合わせ（角）(度)
    double boom_angle_ad_matching = 0.0; // ブーム角合わせ（A/D）
};

// [0x50]/[0x51] 用のブーム長・ブーム角テーブル
struct ParamBoomTable {
    std::vector<double> boom_len;       // ブーム長 (m)
    std::vector<double> boom_len_ad;    // ブーム長 AD
    std::vector<double> boom_angle;     // ブーム角 (度)
    std::vector<double> boom_angle_ad;  // ブーム角 AD
};

// 表示部から受け取る画面情報。応答では目標流量と最大トルクも返す
struct MeasScreen {
    std::string folder;          // フォルダ名
    std::string file;            // ファイル名
    int n_value = 0;             // N値番号
    int seco_pattern = 0;        // 施工パターン番号
    int measure_state = 0;       // 計測状態 0:終了 1:開始 2:一時停止。JSON 名は measurestart_measure_state
    int print = 0;               // 印刷 0:OFF 1:ON
    int method = 0;              // 工法 0:鋼管 1:柱状
    float target_depth = 0.0f;   // 目標深度
    int target_flow = 0;         // 目標流量。応答だけに載せる
    float max_torque = 0.0f;     // 最大トルク。応答だけに載せる
};
MeasScreen g_meas_screen;

// 値を上位バイトから格納する。負数は2の補数になる
void storeUint(uint8_t* buf, std::size_t size, int64_t value);

// 固定長配列へ格納する。サイズは配列長から決まる
template <std::size_t N>
void storeUint(uint8_t (&buf)[N], int64_t value) {
    storeUint(buf, N, value);
}

// 受信バイト列を上位バイトから数値にする。unsigned_value=false のとき先頭バイトを符号付きにする
int64_t getDataFromSerial(const uint8_t* data, std::size_t length, bool unsigned_value = true);

// ヘッダ、版数、識別子、データ長を格納する
void setHeaderCode(SendData& send_data, uint8_t identifier, uint8_t length);
// 0xFF の直後に 0x00 を足し、チェックサムを書いて送信バイト数を返す
int calcCheckCode(SendData& send_data);
// SendData の先頭から packet_len バイトを取り出す
std::vector<uint8_t> packetBytes(const SendData& send_data, int packet_len);

// 受信バッファから1パケット取り出す。足りなければ false。揃った分は buf から消す
bool takePacket(std::vector<uint8_t>& buf, Packet& packet);
// バイト列を 16 進文字列にする
std::string toHex(const uint8_t* data, std::size_t length);
// [0x20] の深度・回転・トルクなどを単位付きで表示する
std::string formatCmd20(const Cmd20& cmd);
// [0x28] のメンテナンス計測値を表示する
std::string formatCmd28(const Cmd28& cmd);

// [0xA0] パラメータ変更(1)の初期値を入れる
void fillCmdA0(CmdA0& cmd, const ParamA0& data);
// [0xA1] パラメータ変更(2)の初期値を入れる。係数は 1/100 や 1/1000 に換算する
void fillCmdA1(CmdA1& cmd, const ParamA1& data);
// [0xAB] 建柱車用設定の初期値を入れる。長さは 1/1000、角度は 1/100
void fillCmdAB(CmdAB& cmd, const ParamAB& data);
// [0x50] Sin-Q用ブーム長テーブル。未設定のADは -9999
void fillCmd50(Cmd50& cmd, const ParamBoomTable& data);
// [0x51] Sin-Q用ブーム角テーブル。未設定のADは -9999
void fillCmd51(Cmd51& cmd, const ParamBoomTable& data);
// [0xA7] 定回転数設定。目標回転は m毎回転 × 改良長 / 100
void fillCmdA7(CmdRevSettingDef& cmd, int depth_target_mm, int space_dig_mm, int mrev,
               int kairyo_len_mm, int wing_cut_up, int wing_cut_down);


namespace {

constexpr const char* kDefaultDevice = "/dev/ttyUSB0";  // 既定のシリアルデバイス
constexpr int kDefaultBaud = 9600;                     // CBR_9600
constexpr int kPollTimeoutMs = 100;                    // poll の待ち時間 (ms)
constexpr int kTcpPort = 5000;                         // 表示部からの TCP 待受ポート
constexpr const char* kDeviceIni = "device.ini";  // 画面情報の保存ファイル

std::mutex g_console_mutex;          // 受信スレッドとメインスレッドの表示を排他する
std::atomic<bool> g_running{true};   // false になると受信ループと入力ループを止める
std::mutex g_meas_mutex;             // 最新の 0x20 を TCP 応答と排他する
std::mutex g_screen_mutex;           // 画面情報を TCP の複数接続と排他する
Cmd20 g_latest_cmd{};                // 直近の計測データ。未受信は 0
double g_max_depth = 0.0;            // 掘削深度の最大値 (m)

// 0x20 を保持し、掘削深度の最大値を更新する
void storeLatestCmd20(const Cmd20& cmd) {
    const double depth = static_cast<double>(getDataFromSerial(cmd.kusakushindo, 3, false)) / 1000.0;
    std::lock_guard<std::mutex> lock(g_meas_mutex);
    g_latest_cmd = cmd;
    if (depth > g_max_depth) {
        g_max_depth = depth;
    }
}

// 標準出力へ1行出す。受信スレッドからも呼ぶので排他する
void printLine(const std::string& text) {
    std::lock_guard<std::mutex> lock(g_console_mutex);
    std::cout << text << std::endl;
}

// 標準エラーへ1行出す。受信スレッドからも呼ぶので排他する
void printError(const std::string& text) {
    std::lock_guard<std::mutex> lock(g_console_mutex);
    std::cerr << text << std::endl;
}

// Ctrl+C / SIGTERM でループを止める
void onSignal(int) { g_running.store(false); }

// 数値のボーレートを termios の定数へ変換する。未対応なら 0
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

// value が prefix で始まるか
bool startsWith(const std::string& value, const char* prefix) {
    return value.rfind(prefix, 0) == 0;
}

// パスが存在するか
bool deviceExists(const std::string& path) {
    return access(path.c_str(), F_OK) == 0;
}

// /dev 以下のシリアルデバイス名を集める
std::vector<std::string> listSerialDevices() {
    std::vector<std::string> devices;
    const char* aliases[] = {"/dev/serial0", "/dev/serial1"};  // ラズパイの UART 別名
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
        // USB-シリアル、CDC、ラズパイ UART、標準シリアル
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

        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);  // 読み書き両用、制御端末にしない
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
        cfmakeraw(&tty);           // 生のバイト列として扱う
        cfsetispeed(&tty, speed);  // 受信ボーレート
        cfsetospeed(&tty, speed);  // 送信ボーレート
        tty.c_cflag |= (CLOCAL | CREAD);  // モデム制御を無視し、受信を有効にする
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;       // ByteSize = 8
        tty.c_cflag &= ~PARENB;   // fParity = 0, Parity = NOPARITY
        tty.c_cflag &= ~CSTOPB;   // StopBits = ONESTOPBIT
        tty.c_cflag &= ~CRTSCTS;  // fOutxCtsFlow = FALSE
        tty.c_iflag &= ~(IXON | IXOFF | IXANY | INPCK | PARMRK);  // ソフトウェアフロー制御とパリティ検査を切る
        tty.c_cc[VMIN] = 0;       // 最低受信バイト数。0 なら待たずに戻る
        tty.c_cc[VTIME] = 1;      // 0.1 秒

        if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
            printError("通信設定に失敗しました: " + std::string(std::strerror(errno)));
            close();
            return false;
        }

        tcflush(fd_, TCIOFLUSH);  // 開いた直後の残りデータを捨てる

        // USB-シリアルや一部の相手機器は DTR/RTS が立っていないと受信しない
        int modem = 0;
        if (ioctl(fd_, TIOCMGET, &modem) == 0) {
            modem |= TIOCM_DTR | TIOCM_RTS;
            ioctl(fd_, TIOCMSET, &modem);
        }

        const int flags = fcntl(fd_, F_GETFL, 0);
        if (flags >= 0) {
            fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);  // 以降はブロッキング読み出し。待ちは poll で行う
        }

        device_ = device;
        baud_ = baud;
        return true;
    }

    // 開いていれば閉じる
    void close() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    bool isOpen() const { return fd_ >= 0; }                 // ポートが開いているか
    const std::string& device() const { return device_; }    // 開いているデバイス名
    int baud() const { return baud_; }                       // 設定したボーレート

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
                    continue;  // シグナルで中断されたら再試行
                }
                printError("送信に失敗しました: " + std::string(std::strerror(errno)));
                return false;
            }
            if (written == 0) {
                printError("送信が0バイトで止まりました。");
                return false;
            }
            offset += static_cast<std::size_t>(written);  // 書けた分だけ進める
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
        pfd.events = POLLIN;  // 受信可能になるまで待つ
        const int ready = ::poll(&pfd, 1, kPollTimeoutMs);
        if (ready < 0) {
            if (errno == EINTR) {
                return true;  // シグナルで中断。ループ継続
            }
            printError("受信待ちに失敗しました: " + std::string(std::strerror(errno)));
            return false;
        }
        if (ready == 0) {
            return true;  // タイムアウト。データなし
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            printError("シリアルポートが切断されました。");
            return false;
        }

        uint8_t buffer[256];
        const ssize_t n = ::read(fd_, buffer, sizeof(buffer));
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN) {
                return true;  // 一時的に読めないだけ
            }
            printError("受信に失敗しました: " + std::string(std::strerror(errno)));
            return false;
        }
        if (n > 0) {
            out.assign(buffer, buffer + n);  // 読めたバイトを返す
        }
        return true;
    }

private:
    int fd_ = -1;                    // シリアルのファイルディスクリプタ。未オープンは -1
    std::string device_;             // 開いているデバイス名
    int baud_ = kDefaultBaud;        // 設定したボーレート
};

// 制御部プロトコルの送受信。Python の SerialComm と同じコマンドを扱う
class SerialComm {
public:
    explicit SerialComm(SerialPort& serial) : serial_(serial) {}

    // ヘッダとチェックサムを付けて1コマンド送る。
    // チェックサムはデータの直後の1バイト。構造体の隙間に書かない。
    bool sendCommand(uint8_t identifier, const uint8_t* payload, uint8_t length) {
        // データ中の 0xFF を 0xFF 00 に置き換え、ヘッダと区別する
        std::vector<uint8_t> stuffed;
        stuffed.reserve(static_cast<std::size_t>(length) * 2);
        for (uint8_t i = 0; i < length; ++i) {
            const uint8_t value = (payload != nullptr) ? payload[i] : 0;
            stuffed.push_back(value);
            if (value == 0xFF) {
                stuffed.push_back(0x00);  // 0xFF の直後に 0x00 を足す
            }
        }

        // ヘッダ、版数、識別子、長さ、データを並べる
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

        // 版数からデータ末尾までの合計の下位 1 バイト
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

    // 構造体をそのままデータ部として送る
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
        // パケット判定の前の生データ。必要なときだけ戻す
        // if (!chunk.empty()) {
        //     const std::size_t shown = std::min(chunk.size(), static_cast<std::size_t>(64));
        //     printLine("[RAW] " + toHex(chunk.data(), shown));
        // }
        buf_.insert(buf_.end(), chunk.begin(), chunk.end());  // 受信バッファへ追加
        Packet packet;
        while (takePacket(buf_, packet)) {  // 揃ったパケットを順に処理する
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

        if (packet.identifier == 0x20 && !packet.payload.empty()) {
            // 実機は末尾の RamPhase が無い 136 バイトで送ることがある。足りない分は 0 のまま表示する
            Cmd20 cmd{};
            const std::size_t n = std::min(packet.payload.size(), sizeof(Cmd20));
            std::memcpy(&cmd, packet.payload.data(), n);
            storeLatestCmd20(cmd);
            printLine(formatCmd20(cmd));
            return;
        }
        if (packet.identifier == 0x28 && packet.payload.size() >= sizeof(Cmd28)) {
            Cmd28 cmd{};
            std::memcpy(&cmd, packet.payload.data(), sizeof(Cmd28));  // メンテナンスデータを構造体へ写す
            printLine(formatCmd28(cmd));
            return;
        }
        if (packet.identifier == 0xC1 && packet.payload.size() >= sizeof(CmdC1)) {
            printLine("[0xC1] version=" + std::to_string(packet.payload[0]));  // 制御部バージョン
            return;
        }
        if (!packet.payload.empty()) {
            printLine("      " + toHex(packet.payload.data(), packet.payload.size()));  // 未対応コマンドは 16 進表示
        }
    }

    SerialPort& serial_;         // 送受信に使うシリアルポート
    std::vector<uint8_t> buf_;   // パケット組み立て用の受信バッファ
};

// 別スレッドでシリアル受信を続ける
void receiveLoop(SerialPort& serial, SerialComm& comm) {
    while (g_running.load()) {
        std::vector<uint8_t> chunk;
        if (!serial.readSome(chunk)) {
            g_running.store(false);  // 切断や受信エラーで全体を止める
            break;
        }
        if (!chunk.empty()) {
            comm.onBytes(chunk);  // 受信バイトをパケット組み立てへ渡す
        }
    }
}

// 上位バイトを付けて数値にする。流速・回転速度など
int64_t withHighByte(uint8_t high, const uint8_t* low, std::size_t low_len, bool unsigned_value) {
    uint8_t bytes[8] = {};
    bytes[0] = high;
    for (std::size_t i = 0; i < low_len && i + 1 < sizeof(bytes); ++i) {
        bytes[i + 1] = low[i];
    }
    return getDataFromSerial(bytes, low_len + 1, unsigned_value);
}

std::string jsonNumber(double value, int digits) {
    char tmp[64];
    std::snprintf(tmp, sizeof(tmp), "%.*f", digits, value);
    return tmp;
}

std::string jsonInt(int64_t value) {
    return std::to_string(value);
}

// 仕様の req_meas_data。data の中身を仕様表の順で出す
std::string formatSetMeasData(const Cmd20& cmd, double max_depth) {
    const double kusakuspeed = static_cast<double>(getDataFromSerial(cmd.kusakuspeed, 3)) / 1000.0;
    const double kusakushindo = static_cast<double>(getDataFromSerial(cmd.kusakushindo, 3, false)) / 1000.0;
    const double kaitenspeed =
        static_cast<double>(withHighByte(cmd.kaitenspeedHigh, cmd.kaitenspeed, 2, true)) / 100.0;
    const double sekisankaiten = static_cast<double>(getDataFromSerial(cmd.sekisankaiten, 3)) / 100.0;
    const double toruku = static_cast<double>(getDataFromSerial(cmd.toruku, 3)) / 1000.0;
    const double atsuinput = static_cast<double>(getDataFromSerial(cmd.atsuinput, 3)) / 1000.0;
    const int64_t ryuspeed = withHighByte(cmd.ryuspeedHigh, cmd.ryuspeed, 2, true);
    const int64_t sekisanryu = withHighByte(cmd.sekisanryuHigh, cmd.sekisanryu, 2, true);
    const double keisyakeizengo = static_cast<double>(getDataFromSerial(cmd.keisyakeizengo, 2, false)) / 10.0;
    const double keisyakeisayu = static_cast<double>(getDataFromSerial(cmd.keisyakeisayu, 2, false)) / 10.0;
    const double kannyuchi = static_cast<double>(getDataFromSerial(cmd.kannyuchi, 3)) / 1000.0;
    const double shihyochi = static_cast<double>(getDataFromSerial(cmd.shihyochi, 3)) / 1000.0;
    const double ichi_x = static_cast<double>(getDataFromSerial(cmd.ichiX, 3)) / 1000.0;
    const double ichi_y = static_cast<double>(getDataFromSerial(cmd.ichiY, 3)) / 1000.0;
    const double takasalevel = static_cast<double>(getDataFromSerial(cmd.takasalevel, 3)) / 1000.0;
    const double senkai = static_cast<double>(getDataFromSerial(cmd.senkai, 2)) / 10.0;
    const double mgotosekisankaiten = static_cast<double>(getDataFromSerial(cmd.mgotosekisankaiten, 3)) / 100.0;
    const double suichoku = static_cast<double>(getDataFromSerial(cmd.suichoku, 2, false)) / 1000.0;
    const double depth_real = static_cast<double>(getDataFromSerial(cmd.depthReal, 3, false)) / 1000.0;
    const double toruku2 = static_cast<double>(getDataFromSerial(cmd.torque2, 3)) / 1000.0;
    const double compin2 = static_cast<double>(getDataFromSerial(cmd.compin2, 3)) / 1000.0;
    const double kajyu = static_cast<double>(getDataFromSerial(cmd.kajyu, 4, false)) / 1000.0;
    const double boom_kaku = static_cast<double>(getDataFromSerial(cmd.boomKaku, 2, false)) / 100.0;
    const double reader_height = static_cast<double>(getDataFromSerial(cmd.readerHeight, 3, false)) / 1000.0;
    const double press_depth = static_cast<double>(getDataFromSerial(cmd.pressDepth, 3, false)) / 1000.0;
    const double torque_setting = static_cast<double>(getDataFromSerial(cmd.torqueSetting, 2)) / 1000.0;
    const double boom_len = static_cast<double>(getDataFromSerial(cmd.BoomLen, 3)) / 1000.0;
    const double boom_kaku1 = static_cast<double>(getDataFromSerial(cmd.BoomKaku1, 2)) / 100.0;
    const double thermometer = static_cast<double>(getDataFromSerial(cmd.thermometer, 2, false)) / 10.0;
    const double pres1 = static_cast<double>(getDataFromSerial(cmd.presPower1, 3, false)) / 1000.0;
    const double pres2 = static_cast<double>(getDataFromSerial(cmd.presPower2, 3, false)) / 1000.0;
    const double boom_oga = static_cast<double>(getDataFromSerial(cmd.BoomOga, 3)) / 1000.0;

    std::ostringstream oss;
    oss << "{\"type\":\"req_meas_data\",\"data\":{"
        << "\"sensa\":" << jsonInt(cmd.sensa) << ","
        << "\"kusakuspeed\":" << jsonNumber(kusakuspeed, 3) << ","
        << "\"kusakushindo\":" << jsonNumber(kusakushindo, 3) << ","
        << "\"kaitenspeed\":" << jsonNumber(kaitenspeed, 2) << ","
        << "\"sekisankaiten\":" << jsonNumber(sekisankaiten, 2) << ","
        << "\"toruku\":" << jsonNumber(toruku, 3) << ","
        << "\"atsuinput\":" << jsonNumber(atsuinput, 3) << ","
        << "\"ryuspeed\":" << jsonInt(ryuspeed) << ","
        << "\"sekisanryu\":" << jsonInt(sekisanryu) << ","
        << "\"keisyakeizengo\":" << jsonNumber(keisyakeizengo, 1) << ","
        << "\"keisyakeisayu\":" << jsonNumber(keisyakeisayu, 1) << ","
        << "\"torukudansu\":" << jsonInt(cmd.torukudansu) << ","
        << "\"ogachaku\":" << jsonInt(cmd.ogachaku) << ","
        << "\"syoukokakou\":" << jsonInt(cmd.syoukokakou) << ","
        << "\"kannyuchi\":" << jsonNumber(kannyuchi, 3) << ","
        << "\"shihyochi\":" << jsonNumber(shihyochi, 3) << ","
        << "\"ichiX\":" << jsonNumber(ichi_x, 3) << ","
        << "\"ichiY\":" << jsonNumber(ichi_y, 3) << ","
        << "\"takasalevel\":" << jsonNumber(takasalevel, 3) << ","
        << "\"senkai\":" << jsonNumber(senkai, 1) << ","
        << "\"mgotosekisankaiten\":" << jsonNumber(mgotosekisankaiten, 2) << ","
        << "\"mgotosekisanryu\":" << jsonInt(getDataFromSerial(cmd.mgotosekisanryu, 2)) << ","
        << "\"fExt\":" << jsonInt(cmd.fExt) << ","
        << "\"message\":" << jsonInt(cmd.message) << ","
        << "\"takasalevelken\":" << jsonInt(cmd.takasalevelken) << ","
        << "\"suichoku\":" << jsonNumber(suichoku, 3) << ","
        << "\"printer\":" << jsonInt(cmd.printer) << ","
        << "\"fFlowDetect\":" << jsonInt(cmd.fFlowDetect) << ","
        << "\"depthReal\":" << jsonNumber(depth_real, 3) << ","
        << "\"ogaDirection\":" << jsonInt(cmd.ogaDirection) << ","
        << "\"toruku2\":" << jsonNumber(toruku2, 3) << ","
        << "\"compin2\":" << jsonNumber(compin2, 3) << ","
        << "\"kajyu\":" << jsonNumber(kajyu, 3) << ","
        << "\"makiOver\":" << jsonInt(cmd.makiOver) << ","
        << "\"winchUpDown\":" << jsonInt(cmd.winchUpDown) << ","
        << "\"boomKaku\":" << jsonNumber(boom_kaku, 2) << ","
        << "\"flowSpeed2\":" << jsonInt(getDataFromSerial(cmd.flowSpeed2, 3)) << ","
        << "\"flowSum2\":" << jsonInt(getDataFromSerial(cmd.flowSum2, 3)) << ","
        << "\"readerHeight\":" << jsonNumber(reader_height, 3) << ","
        << "\"pressDepth\":" << jsonNumber(press_depth, 3) << ","
        << "\"stepCtrl\":" << jsonInt(cmd.stepCtrl) << ","
        << "\"fAutoDrive\":" << jsonInt(cmd.filler2) << ","
        << "\"EmergencyStop\":" << jsonInt(cmd.EmergencyStop) << ","
        << "\"cementAdd\":" << jsonInt(cmd.cementAdd) << ","
        << "\"torqueSetting\":" << jsonNumber(torque_setting, 3) << ","
        << "\"BoomLen\":" << jsonNumber(boom_len, 3) << ","
        << "\"BoomKaku1\":" << jsonNumber(boom_kaku1, 2) << ","
        << "\"thermometer\":" << jsonNumber(thermometer, 1) << ","
        << "\"mainPulse\":" << jsonInt(getDataFromSerial(cmd.mainPulse, 4)) << ","
        << "\"N_WireState\":" << jsonInt(getDataFromSerial(cmd.N_WireState, 2)) << ","
        << "\"presPower1\":" << jsonNumber(pres1, 3) << ","
        << "\"presPower2\":" << jsonNumber(pres2, 3) << ","
        << "\"BoomOga\":" << jsonNumber(boom_oga, 3) << ","
        << "\"bumdeg_n_1\":" << jsonNumber(static_cast<double>(getDataFromSerial(cmd.bumdeg_n[0], 2, false)) / 100.0, 2) << ","
        << "\"bumdeg_n_2\":" << jsonNumber(static_cast<double>(getDataFromSerial(cmd.bumdeg_n[1], 2, false)) / 100.0, 2) << ","
        << "\"bumdeg_n_3\":" << jsonNumber(static_cast<double>(getDataFromSerial(cmd.bumdeg_n[2], 2, false)) / 100.0, 2) << ","
        << "\"bumdeg_n_4\":" << jsonNumber(static_cast<double>(getDataFromSerial(cmd.bumdeg_n[3], 2, false)) / 100.0, 2) << ","
        << "\"mjs\":" << jsonInt(cmd.mjs) << ","
        << "\"mjsStep\":" << jsonInt(getDataFromSerial(cmd.mjsStep, 2)) << ","
        << "\"AutoRam\":" << jsonInt(cmd.AutoRam) << ","
        << "\"IndexDepth\":" << jsonInt(cmd.IndexDepth) << ","
        << "\"Blow\":" << jsonInt(cmd.Blow) << ","
        << "\"RamPhase\":" << jsonInt(cmd.RamPhase) << ","
        << "\"max_depth\":" << jsonNumber(max_depth, 3)
        << "}}\n";
    return oss.str();
}

std::string currentMeasJson() {
    std::lock_guard<std::mutex> lock(g_meas_mutex);
    return formatSetMeasData(g_latest_cmd, g_max_depth);
}

// JSON の文字列に入れるとき、引用符と円記号の前に円記号を足す
std::string jsonEscape(const std::string& text) {
    std::string out;
    out.reserve(text.size());
    for (char c : text) {
        if (c == '"' || c == '\\') {
            out.push_back('\\');
        }
        out.push_back(c);
    }
    return out;
}

// 仕様の req_meas_screen。保持している画面情報を返す
std::string formatReqMeasScreen(const MeasScreen& screen) {
    std::ostringstream oss;
    oss << "{\"type\":\"req_meas_screen\",\"data\":{"
        << "\"folder\":\"" << jsonEscape(screen.folder) << "\","
        << "\"file\":\"" << jsonEscape(screen.file) << "\","
        << "\"n_value\":" << jsonInt(screen.n_value) << ","
        << "\"seco_pattern\":" << jsonInt(screen.seco_pattern) << ","
        << "\"measure_state\":" << jsonInt(screen.measure_state) << ","
        << "\"print\":" << jsonInt(screen.print) << ","
        << "\"method\":" << jsonInt(screen.method) << ","
        << "\"target_depth\":" << jsonNumber(screen.target_depth, 3) << ","
        << "\"target_flow\":" << jsonInt(screen.target_flow) << ","
        << "\"max_torque\":" << jsonNumber(screen.max_torque, 3)
        << "}}\n";
    return oss.str();
}

std::string currentScreenJson() {
    std::lock_guard<std::mutex> lock(g_screen_mutex);
    return formatReqMeasScreen(g_meas_screen);
}

// "key" の次の値の位置を返す。無ければ false
bool jsonValuePos(const std::string& json, const char* key, std::size_t& pos) {
    const std::string pattern = std::string("\"") + key + "\"";
    const std::size_t found = json.find(pattern);
    if (found == std::string::npos) {
        return false;
    }
    pos = json.find(':', found + pattern.size());
    if (pos == std::string::npos) {
        return false;
    }
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) {
        ++pos;
    }
    return pos < json.size();
}

// key の文字列を取り出す。無ければ変えない
void jsonReadString(const std::string& json, const char* key, std::string& out) {
    std::size_t pos = 0;
    if (!jsonValuePos(json, key, pos) || json[pos] != '"') {
        return;
    }
    ++pos;
    std::string value;
    while (pos < json.size() && json[pos] != '"') {
        if (json[pos] == '\\' && pos + 1 < json.size()) {
            ++pos;
        }
        value.push_back(json[pos]);
        ++pos;
    }
    out = value;
}

// key の整数を取り出す。無ければ変えない
void jsonReadInt(const std::string& json, const char* key, int& out) {
    std::size_t pos = 0;
    if (!jsonValuePos(json, key, pos)) {
        return;
    }
    char* end = nullptr;
    const long value = std::strtol(json.c_str() + pos, &end, 10);
    if (end != json.c_str() + pos) {
        out = static_cast<int>(value);
    }
}

// key の小数を取り出す。無ければ変えない
void jsonReadFloat(const std::string& json, const char* key, float& out) {
    std::size_t pos = 0;
    if (!jsonValuePos(json, key, pos)) {
        return;
    }
    char* end = nullptr;
    const float value = std::strtof(json.c_str() + pos, &end);
    if (end != json.c_str() + pos) {
        out = value;
    }
}

// 前後の空白を除く
std::string trimCopy(const std::string& text) {
    std::size_t begin = 0;
    while (begin < text.size() && (text[begin] == ' ' || text[begin] == '\t' || text[begin] == '\r')) {
        ++begin;
    }
    std::size_t end = text.size();
    while (end > begin && (text[end - 1] == ' ' || text[end - 1] == '\t' || text[end - 1] == '\r')) {
        --end;
    }
    return text.substr(begin, end - begin);
}

// 画面情報を device.ini へ書く
bool saveDeviceIni() {
    MeasScreen screen;
    {
        std::lock_guard<std::mutex> lock(g_screen_mutex);
        screen = g_meas_screen;
    }
    std::ofstream out(kDeviceIni, std::ios::trunc);
    if (!out) {
        return false;
    }
    out << "[meas_screen]\n"
        << "folder=" << screen.folder << "\n"
        << "file=" << screen.file << "\n"
        << "n_value=" << screen.n_value << "\n"
        << "seco_pattern=" << screen.seco_pattern << "\n"
        << "measure_state=" << screen.measure_state << "\n"
        << "print=" << screen.print << "\n"
        << "method=" << screen.method << "\n"
        << "target_depth=" << screen.target_depth << "\n"
        << "target_flow=" << screen.target_flow << "\n"
        << "max_torque=" << screen.max_torque << "\n";
    return static_cast<bool>(out);
}

// device.ini を読む。ファイルが無ければ false
bool loadDeviceIni() {
    std::ifstream in(kDeviceIni);
    if (!in) {
        return false;
    }
    MeasScreen screen;
    {
        std::lock_guard<std::mutex> lock(g_screen_mutex);
        screen = g_meas_screen;  // 書いていない項目は今の値を残す
    }
    std::string line;
    while (std::getline(in, line)) {
        line = trimCopy(line);
        if (line.empty() || line[0] == '#' || line[0] == ';' || line[0] == '[') {
            continue;
        }
        const std::size_t eq = line.find('=');
        if (eq == std::string::npos) {
            continue;
        }
        const std::string key = trimCopy(line.substr(0, eq));
        const std::string value = trimCopy(line.substr(eq + 1));
        if (key == "folder") {
            screen.folder = value;
        } else if (key == "file") {
            screen.file = value;
        } else if (key == "n_value") {
            screen.n_value = std::atoi(value.c_str());
        } else if (key == "seco_pattern") {
            screen.seco_pattern = std::atoi(value.c_str());
        } else if (key == "print") {
            screen.print = std::atoi(value.c_str());
        } else if (key == "method") {
            screen.method = std::atoi(value.c_str());
        } else if (key == "target_depth") {
            screen.target_depth = static_cast<float>(std::atof(value.c_str()));
        } else if (key == "target_flow") {
            screen.target_flow = std::atoi(value.c_str());
        } else if (key == "max_torque") {
            screen.max_torque = static_cast<float>(std::atof(value.c_str()));
        }
    }
    std::lock_guard<std::mutex> lock(g_screen_mutex);
    g_meas_screen = screen;
    return true;
}

// send_meas_screen の data を画面情報へ入れる。無い項目は今の値のまま
void storeMeasScreen(const std::string& json) {
    {
        std::lock_guard<std::mutex> lock(g_screen_mutex);
        jsonReadString(json, "folder", g_meas_screen.folder);
        jsonReadString(json, "file", g_meas_screen.file);
        jsonReadInt(json, "n_value", g_meas_screen.n_value);
        jsonReadInt(json, "seco_pattern", g_meas_screen.seco_pattern);
        jsonReadInt(json, "measure_state", g_meas_screen.measure_state);
        jsonReadInt(json, "print", g_meas_screen.print);
        jsonReadInt(json, "method", g_meas_screen.method);
        jsonReadFloat(json, "target_depth", g_meas_screen.target_depth);
    }
    if (!saveDeviceIni()) {
        printError("画面情報を device.ini に書けません。");
    }
}

// 先頭の { から } まで揃っていれば true。文字列の中の括弧は数えない
bool jsonObjectComplete(const std::string& text) {
    int depth = 0;
    bool in_string = false;
    bool escape = false;
    bool started = false;
    for (char c : text) {
        if (in_string) {
            if (escape) {
                escape = false;
                continue;
            }
            if (c == '\\') {
                escape = true;
                continue;
            }
            if (c == '"') {
                in_string = false;
            }
            continue;
        }
        if (c == '"') {
            in_string = true;
            continue;
        }
        if (c == '{') {
            started = true;
            ++depth;
        } else if (c == '}') {
            --depth;
            if (started && depth == 0) {
                return true;
            }
        }
    }
    return false;
}

// ソケットへ最後まで書く
bool sendAll(int fd, const std::string& text) {
    std::size_t offset = 0;
    while (offset < text.size()) {
        const ssize_t n = ::send(fd, text.data() + offset, text.size() - offset, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (n == 0) {
            return false;
        }
        offset += static_cast<std::size_t>(n);
    }
    return true;
}

// 受信バイトをログ用の文字列にする。文字ならそのまま、それ以外は 16 進
std::string tcpLogText(const uint8_t* data, std::size_t length) {
    std::string text;
    text.reserve(length);
    for (std::size_t i = 0; i < length; ++i) {
        const unsigned char c = data[i];
        if (c == '\r' || c == '\n') {
            continue;
        }
        if (c < 0x20 || c >= 0x7f) {
            return std::to_string(length) + " bytes " + toHex(data, length);
        }
        text.push_back(static_cast<char>(c));
    }
    return text;
}

// get_meas_data なら req_meas_data を返す。送れなければ false
bool replyIfMeasRequest(int fd, const std::string& line) {
    if (line.find("get_meas_data") == std::string::npos) {
        return true;
    }
    if (!sendAll(fd, currentMeasJson())) {
        return false;
    }
    // printLine("[TCP] 応答 req_meas_data");
    return true;
}

// 画面情報の送信と取得を処理する。送れなければ false
bool handleDisplayMessage(int fd, const std::string& line) {
    if (line.find("send_meas_screen") != std::string::npos) {
        storeMeasScreen(line);  // 表示部の設定を覚える。仕様上の返事は無い
    }
    if (line.find("get_meas_screen") != std::string::npos) {
        if (!sendAll(fd, currentScreenJson())) {
            return false;
        }
        // printLine("[TCP] 応答 req_meas_screen");
    }
    return replyIfMeasRequest(fd, line);
}

// 表示部の 1 接続。get_meas_data に req_meas_data を返す
void serveDisplayClient(int fd) {
    std::string pending;
    uint8_t chunk[1024];
    while (g_running.load()) {
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, kPollTimeoutMs);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            printError("TCP 受信待ちに失敗しました: " + std::string(std::strerror(errno)));
            break;
        }
        if (ready == 0) {
            continue;
        }
        const ssize_t n = ::recv(fd, chunk, sizeof(chunk), 0);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            printError("TCP 受信に失敗しました: " + std::string(std::strerror(errno)));
            break;
        }
        if (n == 0) {
            // printLine("[TCP] 受信データなしで切断");
            break;
        }
        // 文字でもバイナリでも、届いたバイト数と中身を出す
        // printLine("[TCP RX] " + std::to_string(n) + " bytes " +
        //           tcpLogText(chunk, static_cast<std::size_t>(n)));
        // printLine("[TCP HEX] " + toHex(chunk, static_cast<std::size_t>(n)));
        pending.append(reinterpret_cast<const char*>(chunk), reinterpret_cast<const char*>(chunk) + n);
        std::size_t pos = 0;
        while ((pos = pending.find('\n')) != std::string::npos) {
            std::string line = pending.substr(0, pos);
            pending.erase(0, pos + 1);
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            if (!handleDisplayMessage(fd, line)) {
                ::close(fd);
                return;
            }
        }
        // 改行なしでも、要求が揃っていれば処理する。設定送信は JSON が閉じるまで待つ
        const bool screen_send_ready =
            pending.find("send_meas_screen") != std::string::npos && jsonObjectComplete(pending);
        const bool screen_get_ready = pending.find("get_meas_screen") != std::string::npos;
        const bool meas_get_ready = pending.find("get_meas_data") != std::string::npos;
        if (screen_send_ready || screen_get_ready || meas_get_ready) {
            if (!handleDisplayMessage(fd, pending)) {
                ::close(fd);
                return;
            }
            pending.clear();
        }
        if (pending.size() > 8192) {
            pending.clear();  // コマンドにならないデータを捨てる
        }
    }
    ::close(fd);
}

// 表示部からの TCP 接続を待つ。ポート 5000
void tcpHostLoop() {
    const int listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd < 0) {
        printError("TCP ソケットを作れません: " + std::string(std::strerror(errno)));
        return;
    }
    int yes = 1;
    ::setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(kTcpPort);
    if (::bind(listen_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
        ::listen(listen_fd, 8) != 0) {
        printError("TCP 待受に失敗しました: " + std::string(std::strerror(errno)));
        ::close(listen_fd);
        return;
    }
    // printLine("TCP 待受: 0.0.0.0:" + std::to_string(kTcpPort));

    // 先に繋いだ接続がコマンドを送らなくても、次の接続を受け付ける
    std::vector<std::thread> clients;
    while (g_running.load()) {
        pollfd pfd{};
        pfd.fd = listen_fd;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, kPollTimeoutMs);
        if (ready <= 0) {
            continue;
        }
        sockaddr_in peer{};
        socklen_t peer_len = sizeof(peer);
        const int client = ::accept(listen_fd, reinterpret_cast<sockaddr*>(&peer), &peer_len);
        if (client < 0) {
            continue;
        }
        // char ip[INET_ADDRSTRLEN] = {};
        // inet_ntop(AF_INET, &peer.sin_addr, ip, sizeof(ip));
        // printLine(std::string("[TCP] 接続 ") + ip + ":" + std::to_string(ntohs(peer.sin_port)));
        clients.emplace_back(serveDisplayClient, client);
    }
    ::close(listen_fd);
    for (auto& client : clients) {
        if (client.joinable()) {
            client.join();
        }
    }
}

// 起動引数と接続後コマンドの使い方を出す
void printUsage(const char* exe) {
    std::cout << "使い方:\n"
              << "  " << exe << "                         /dev/ttyUSB0 に 9600 8N1 で接続\n"
              << "  " << exe << " --list                  シリアルデバイス一覧\n"
              << "  " << exe << " /dev/ttyUSB0 9600       デバイスとボーレートを指定して接続\n"
              << "\n"
              << "表示部は TCP 5000 へ {\"type\":\"get_meas_data\"} を送る。\n"
              << "応答は {\"type\":\"req_meas_data\",\"data\":{...}} 。\n"
              << "設定の取得は {\"type\":\"get_meas_screen\"}、応答は req_meas_screen。\n"
              << "設定の保存は {\"type\":\"send_meas_screen\",\"data\":{...}}。\n"
              << "終了は Ctrl+C\n";
}

// 見つかったシリアルデバイスを一覧表示する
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

}  // namespace

int main(int argc, char* argv[]) {
    // Ctrl+C で受信ループを止める
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    if (argc >= 2) {
        const std::string arg1 = argv[1];
        if (arg1 == "-h" || arg1 == "--help") {
            printUsage(argv[0]);  // 使い方だけ出して終了
            return 0;
        }
        if (arg1 == "--list" || arg1 == "-l") {
            printAvailableDevices();  // デバイス一覧だけ出して終了
            return 0;
        }
    }

    int baud = kDefaultBaud;
    if (argc >= 3) {
        baud = std::atoi(argv[2]);  // 第2引数はボーレート
        if (baud <= 0) {
            printError("ボーレートが不正です。");
            return 1;
        }
    }

    const std::string device = (argc >= 2) ? argv[1] : kDefaultDevice;  // 第1引数はデバイス名
    SerialPort serial;
    if (!serial.open(device, baud)) {
        printAvailableDevices();  // 開けなかったときは候補を出す
        return 1;
    }

    SerialComm comm(serial);
    printLine("接続しました: " + serial.device() + "  " + std::to_string(serial.baud()) + " 8N1");
    // printLine("受信バイトは [RAW] と出ます。出ないときは配線、GND、デバイス名を確認してください。");
    printLine("終了は Ctrl+C");

    // INI が無ければ、この初期値を device.ini に書く
    g_meas_screen.folder = "test";
    g_meas_screen.file = "001";
    g_meas_screen.n_value = 1;
    g_meas_screen.seco_pattern = 1;
    g_meas_screen.measure_state = 0;
    g_meas_screen.print = 1;
    g_meas_screen.method = 0;
    g_meas_screen.target_depth = 100.0;
    g_meas_screen.target_flow = 100.0;
    if (!loadDeviceIni()) {
        if (!saveDeviceIni()) {
            printError("画面情報を device.ini に書けません。");
        }
    }

    // 受信と、表示部向け TCP は別スレッド
    std::thread tcp_host(tcpHostLoop);
    std::thread receiver(receiveLoop, std::ref(serial), std::ref(comm));
    // 制御部へバージョン要求だけ送る。計測開始(0x70)は送らない
    comm.send0xC1();
    comm.send0xAE(1000);
    if (receiver.joinable()) {
        receiver.join();  // Ctrl+C か切断まで受信を続ける
    }
    if (tcp_host.joinable()) {
        tcp_host.join();
    }
    serial.close();
    if (!saveDeviceIni()) {
        printError("画面情報を device.ini に書けません。");
    }
    printLine("切断しました。");
    return 0;
}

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
            const std::size_t shown = std::min(buf.size(), static_cast<std::size_t>(16));
            std::cerr << "[CSUM] チェックサム不一致 "
                      << toHex(buf.data(), shown) << std::endl;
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
