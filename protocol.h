#pragma once

// 制御部とのシリアル通信プロトコル定義
// パケット形式: ヘッダ 00 FF FF FF、版数 0x12
// 多バイト値は上位バイトから格納する（ビッグエンディアン）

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
