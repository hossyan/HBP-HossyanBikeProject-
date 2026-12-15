// =====================================================================
//  ActuatorNet 用データ収集ファーム（後輪のみ / M5Stack Core2 + CyberGear）
//
//  100 Hz の固定周期で
//    1. 後輪へ速度指令を送る（指令は % で作り、MAX_SPEED_RAD_S を掛けて rad/s に変換）
//    2. CyberGear の応答から角速度 [rad/s] を受け取る
//    3. 同じ応答からトルク [Nm] と温度 [℃] も受け取る
//    4. Core2 内蔵 IMU の加速度 x,y,z [m/s^2] を読む
//    5. 後輪の角速度を積分して、前後方向の位置（簡易オドメトリ）を求める（M5Stack 内部だけで使い、出力はしない）
//       → RAMP / STEP は、前後 ±ODOM_LIMIT_M の範囲から出ないように指令をランダムに決める
//       → どのモードでも、範囲の外へ向かう指令は 0 にする（安全のためのガード）
//  を行い、計測中だけ 1 行ずつシリアルへ送ります（PC 側は serial_to_csv.py で CSV 化）。
//
//  操作
//    待機中 : 画面の波形ボタン（SINE / RAMP / STEP / ZERO / RANDOM / BANBAN）で波形を選ぶ
//             PS4 の ○ または 画面の START ボタン で計測開始
//    計測中 : PS4 の × / PS ボタン または 画面のどこかをタッチ で停止
//             （計測中は処理を軽くするため画面を一切更新しません）
//
//  シリアル出力の形式
//    #START,<波形名>,<100%のrad/s>,<周期ms>
//    D,<サンプル番号>,<指令%>,<角速度rad/s>,<トルクNm>,<温度℃>,<ax>,<ay>,<az>,<flags>
//    #STOP,<サンプル数>,<周期遅れで飛んだ数>,<CAN応答タイムアウト数>,<停止理由>,<ガードで指令を0にした回数>
//    flags: bit0=モーターの応答なし（前回の値のまま） bit2=モーターが故障ビットを報告
//           bit3=範囲ガードで指令を 0 にした
// =====================================================================
#include <Arduino.h>
#include <M5Unified.h>
#include <SPI.h>
#include <mcp_can.h>
#include <PS4Controller.h>
#include <math.h>
#include <string.h>

// =====================================================================
//  ★ ここを書き換えて調整してください
// =====================================================================
const float MAX_SPEED_RAD_S = 10.0f;        // 指令 100% のときの目標角速度 [rad/s]

#define REAR_MOTOR_ID   0x7E                 // 後輪の CyberGear の ID
#define MASTER_ID       0x00
const char* PS4_MAC = "08:F9:E0:F5:E7:D6";

const uint32_t SERIAL_BAUD = 921600;         // 文字化けする場合は 115200 に（Python 側も同じ値に）

// --- 波形の設定（README 4.3 / Q2 に準拠） ---
const float GAP_S = 1.0f;                    // 区間と区間のあいだのゼロ指令 [s]

const float SINE_AMP_STEP = 10.0f;           // 正弦波：振幅の刻み [%]
const float SINE_AMP_MAX  = 30.0f;           // 正弦波：最大振幅 [%]
const float SINE_FREQS[]  = {0.2f, 0.3f, 0.45f, 0.7f, 1.0f, 1.67f};  // 対数間隔 [Hz]
const int   SINE_CYCLES_MIN = 2;             // 1区間の周期数（この範囲でランダム）
const int   SINE_CYCLES_MAX = 4;

const float RAMP_AMP_STEP = 10.0f;           // ランプ：到達値の刻み [%]
const float RAMP_AMP_MAX  = 70.0f;
const float RAMP_RISE_MIN_S = 0.5f;          // 立ち上がり時間（この範囲でランダム）[s]
const float RAMP_RISE_MAX_S = 2.85f;
const float RAMP_HOLD_S     = 1.0f;          // 到達値で保持する時間 [s]

const float STEP_AMP_STEP = 5.0f;            // ステップ：振幅の刻み [%]
const float STEP_AMP_MAX  = 100.0f;
const float STEP_HOLD_MIN_S = 1.5f;          // ステップを保持する時間（この範囲でランダム）[s]
const float STEP_HOLD_MAX_S = 3.0f;

const float ZERO_SEG_S = 5.0f;               // ゼロ：1区間の長さ [s]

// ランダム：RANDOM_HOLD_S ごとに −RANDOM_RANGE_RAD_S 〜 +RANDOM_RANGE_RAD_S の一様乱数に切り替える
const float RANDOM_RANGE_RAD_S = 1.0f;       // 範囲 ±[rad/s]
const float RANDOM_HOLD_S      = 1.0f;       // 値を保持する時間 [s]

// バンバン：+BANBAN_AMP_RAD_S と −BANBAN_AMP_RAD_S を BANBAN_FREQ_HZ で切り替える
const float BANBAN_FREQ_HZ   = 10.0f;        // 周波数 [Hz]（1周期 = + と − が半周期ずつ）
const float BANBAN_AMP_RAD_S = 5.0f;         // 振幅 [rad/s]
const float BANBAN_SEG_S     = 5.0f;         // 1区間の長さ [s]（区間のあいだにゼロは入れず、続けて出す）

// --- 簡易オドメトリ（前後の位置）---
//  計測開始の位置を 0 として、後輪の角速度 × 半径 を積分します。計測は範囲の中央から始めてください。
const float WHEEL_DIAMETER_M  = 0.300f;      // 後輪の直径 [m]
const float WHEEL_GEAR_RATIO  = 1.0f;        // 車輪の回転数 ÷ モーター出力軸の回転数（直結なら 1.0）
const float ODOM_SIGN         = 1.0f;        // 角速度が正のときに前進なら 1.0、後退なら -1.0
const float ODOM_LIMIT_M      = 1.5f;        // 前後この距離から出ない [m]
const float ODOM_PLAN_MARGIN_M = 0.3f;       // RAMP/STEP の計画では、終点を (ODOM_LIMIT_M − これ) 以内にする [m]
const float ODOM_STOP_TIME_S  = 0.4f;        // ガード：今の速度のままこの時間進んだ位置が範囲外なら、外向きの指令を 0 にする [s]

// ※ RANDOM と BANBAN は rad/s で指定しますが、CSV の rear_cmd には他と同じく % で記録します
//    （% = rad/s ÷ MAX_SPEED_RAD_S × 100。MAX_SPEED_RAD_S を超える分は 100% で頭打ち）
// =====================================================================

// --- 周期 ---
const uint32_t PERIOD_US      = 10000;       // 100 Hz
const float    DT             = 0.01f;
const uint32_t CAN_TIMEOUT_US = 3000;        // 応答待ちの上限 [us]

// --- ハードウェア ---
const int SPI_CS_PIN = 27;
MCP_CAN CAN0(SPI_CS_PIN);

// --- CyberGear 通信タイプ（拡張 ID の上位 5bit） ---
#define TYPE_FEEDBACK     0x02
#define TYPE_ENABLE       0x03
#define TYPE_STOP         0x04
#define TYPE_PARAM_WRITE  0x12   // 18

// --- CyberGear パラメータ ---
#define INDEX_RUN_MODE    0x7005   // 0:運動制御 1:位置 2:速度 3:電流
#define INDEX_SPD_REF     0x700A   // 目標速度 [rad/s]
#define RUN_MODE_SPEED    2

// CyberGear の応答の範囲（仕様書の値。角速度は ±30 rad/s）
const float P_MIN = -12.5f, P_MAX = 12.5f;
const float V_MIN = -30.0f, V_MAX = 30.0f;
const float T_MIN = -12.0f, T_MAX = 12.0f;

// --- 波形 ---
enum Wave { WAVE_SINE = 0, WAVE_RAMP, WAVE_STEP, WAVE_ZERO, WAVE_RANDOM, WAVE_BANBAN, WAVE_COUNT };
const char* WAVE_NAMES[WAVE_COUNT]  = {"sine", "ramp", "step", "zero", "random", "banban"};
const char* WAVE_LABELS[WAVE_COUNT] = {"SINE", "RAMP", "STEP", "ZERO", "RANDOM", "BANBAN"};

float rad_s_to_pct(float rad_s) { return rad_s / MAX_SPEED_RAD_S * 100.0f; }

// =====================================================================
//  簡易オドメトリ
// =====================================================================
float odom_x = 0.0f;                 // 前後の位置 [m]（計測開始時 = 0、前進が +）
uint32_t guard_count = 0;            // ガードで指令を 0 にした回数

// モーターの角速度 [rad/s] → 車体の速度 [m/s]
float motor_rad_s_to_mps(float rad_s) {
    return ODOM_SIGN * rad_s * WHEEL_GEAR_RATIO * (WHEEL_DIAMETER_M * 0.5f);
}

// 指令 [%] → 指令どおりに回ったときの車体の速度 [m/s]
float pct_to_mps(float pct) {
    return motor_rad_s_to_mps(pct / 100.0f * MAX_SPEED_RAD_S);
}

// 速度 v [m/s] で、今の位置から計画の範囲 ±(ODOM_LIMIT_M − ODOM_PLAN_MARGIN_M) に達するまでの時間 [s]
float allowed_time(float v) {
    if (fabsf(v) < 1e-6f) return 1e9f;
    float edge = ODOM_LIMIT_M - ODOM_PLAN_MARGIN_M;
    float target = (v > 0) ? edge : -edge;
    float t = (target - odom_x) / v;
    return t > 0 ? t : 0.0f;
}

// =====================================================================
//  ランダムな順番で値を取り出す「山札」
//  （全段階を1回ずつ使い切ってから混ぜ直すので、各段階の回数がそろう）
// =====================================================================
struct Deck {
    float items[64];
    int   order[64];
    int   n = 0;
    int   pos = 0;
};

float rand01() { return (float)esp_random() / 4294967295.0f; }

void deck_shuffle(Deck& d) {
    for (int i = 0; i < d.n; i++) d.order[i] = i;
    for (int i = d.n - 1; i > 0; i--) {
        int j = esp_random() % (i + 1);
        int tmp = d.order[i]; d.order[i] = d.order[j]; d.order[j] = tmp;
    }
    d.pos = 0;
}

// ±step, ±2step, ..., ±max を作る
void deck_init_levels(Deck& d, float step, float maxv) {
    d.n = 0;
    int levels = (int)roundf(maxv / step);
    for (int i = 1; i <= levels && d.n + 2 <= 64; i++) {
        d.items[d.n++] =  step * i;
        d.items[d.n++] = -step * i;
    }
    deck_shuffle(d);
}

void deck_init_list(Deck& d, const float* values, int n) {
    d.n = 0;
    for (int i = 0; i < n && i < 64; i++) d.items[d.n++] = values[i];
    deck_shuffle(d);
}

float deck_draw(Deck& d) {
    if (d.pos >= d.n) deck_shuffle(d);
    return d.items[d.order[d.pos++]];
}

Deck sine_amp_deck, sine_freq_deck, ramp_amp_deck, step_amp_deck;

// =====================================================================
//  波形の生成（1 サンプルずつ）
// =====================================================================
enum SegKind { SEG_GAP, SEG_SINE, SEG_RAMP, SEG_STEP, SEG_ZERO, SEG_RANDOM, SEG_BANBAN };

struct Generator {
    SegKind kind = SEG_GAP;
    int   len = 0;       // 区間のサンプル数
    int   i = 0;         // 区間内の位置
    float amp = 0;       // [%]
    float freq = 0;      // [Hz]
    int   n_rise = 1;    // ランプの立ち上がりサンプル数
    int   n_hold = 0;    // ランプの保持サンプル数
    int   n_half = 1;    // バンバンの半周期サンプル数
} gen;

int sec_to_n(float s) { int n = (int)roundf(s / DT); return n < 1 ? 1 : n; }

int selected_wave = WAVE_STEP;

void gen_reset() {
    // 毎回、静止状態（ゼロ指令）から始める
    gen.kind = SEG_GAP;
    gen.len  = sec_to_n(GAP_S);
    gen.i    = 0;
}

// 範囲内に収まる区間が見つからなかったとき：ゼロ指令で 1 区間待つ
void set_zero_segment() {
    gen.kind = SEG_ZERO;
    gen.len  = sec_to_n(GAP_S);
}

// 振幅 mag [%] の +/− のうち、必要な時間 t_need [s] を確保できる向きをランダムに選ぶ。
// 選べたら符号付きの振幅を *amp に、その向きで使える時間を *t_allow に入れて true を返す。
bool choose_direction(float mag, float t_need, float* amp, float* t_allow) {
    float t_pos = allowed_time(pct_to_mps(+mag));
    float t_neg = allowed_time(pct_to_mps(-mag));
    bool ok_pos = t_pos >= t_need;
    bool ok_neg = t_neg >= t_need;
    if (!ok_pos && !ok_neg) return false;
    bool use_pos = (ok_pos && ok_neg) ? (esp_random() & 1) : ok_pos;
    *amp     = use_pos ? +mag : -mag;
    *t_allow = use_pos ? t_pos : t_neg;
    return true;
}

// ステップ：移動距離 ≒ 速度 × 保持時間
bool plan_step() {
    for (int attempt = 0; attempt < step_amp_deck.n; attempt++) {
        float mag = fabsf(deck_draw(step_amp_deck));
        float amp, t_allow;
        if (!choose_direction(mag, STEP_HOLD_MIN_S, &amp, &t_allow)) continue;   // この振幅は今の位置では無理
        float t_max = fminf(STEP_HOLD_MAX_S, t_allow);
        float hold  = STEP_HOLD_MIN_S + rand01() * (t_max - STEP_HOLD_MIN_S);
        gen.kind = SEG_STEP;
        gen.amp  = amp;
        gen.len  = sec_to_n(hold);
        return true;
    }
    return false;
}

// ランプ（上り → 保持 → 下り）：移動距離 ≒ 速度 × (立ち上がり時間 + 保持時間)
bool plan_ramp() {
    for (int attempt = 0; attempt < ramp_amp_deck.n; attempt++) {
        float mag = fabsf(deck_draw(ramp_amp_deck));
        float amp, t_allow;
        if (!choose_direction(mag, RAMP_RISE_MIN_S + RAMP_HOLD_S, &amp, &t_allow)) continue;
        float rise_max = fminf(RAMP_RISE_MAX_S, t_allow - RAMP_HOLD_S);
        float rise     = RAMP_RISE_MIN_S + rand01() * (rise_max - RAMP_RISE_MIN_S);
        gen.kind   = SEG_RAMP;
        gen.amp    = amp;
        gen.n_rise = sec_to_n(rise);
        gen.n_hold = sec_to_n(RAMP_HOLD_S);
        gen.len    = 2 * gen.n_rise + gen.n_hold;
        return true;
    }
    return false;
}

void gen_start_next() {
    gen.i = 0;
    // RANDOM と BANBAN は区間のあいだにゼロを入れず、続けて出す
    bool continuous = (selected_wave == WAVE_RANDOM || selected_wave == WAVE_BANBAN);
    if (gen.kind != SEG_GAP && !continuous) {   // 信号の後には必ずゼロ区間
        gen.kind = SEG_GAP;
        gen.len  = sec_to_n(GAP_S);
        return;
    }
    switch (selected_wave) {
    case WAVE_SINE: {
        gen.kind = SEG_SINE;
        gen.amp  = deck_draw(sine_amp_deck);       // 符号は位相の反転になる
        gen.freq = deck_draw(sine_freq_deck);
        int cycles = SINE_CYCLES_MIN + (int)(esp_random() % (SINE_CYCLES_MAX - SINE_CYCLES_MIN + 1));
        gen.len = sec_to_n(cycles / gen.freq);     // 周期の整数倍で終わる → 0 に戻る
        break;
    }
    case WAVE_RAMP:
        if (!plan_ramp()) set_zero_segment();
        break;
    case WAVE_STEP:
        if (!plan_step()) set_zero_segment();
        break;
    case WAVE_RANDOM: {
        gen.kind = SEG_RANDOM;
        float r  = (2.0f * rand01() - 1.0f) * RANDOM_RANGE_RAD_S;   // −R 〜 +R
        gen.amp  = rad_s_to_pct(r);
        gen.len  = sec_to_n(RANDOM_HOLD_S);
        break;
    }
    case WAVE_BANBAN: {
        gen.kind   = SEG_BANBAN;
        gen.amp    = rad_s_to_pct(BANBAN_AMP_RAD_S);
        gen.n_half = sec_to_n(0.5f / BANBAN_FREQ_HZ);
        int full   = 2 * gen.n_half;
        int cycles = (int)roundf(BANBAN_SEG_S / (full * DT));
        if (cycles < 1) cycles = 1;
        gen.len    = full * cycles;          // 周期の整数倍にして、区間のつなぎ目でも位相がずれないようにする
        break;
    }
    default:
        gen.kind = SEG_ZERO;
        gen.len  = sec_to_n(ZERO_SEG_S);
        break;
    }
}

// 次のサンプルの指令 [%] を返す
float gen_next() {
    if (gen.i >= gen.len) gen_start_next();
    int   idx = gen.i++;
    float t   = idx * DT;
    float v   = 0.0f;
    switch (gen.kind) {
    case SEG_SINE:
        v = gen.amp * sinf(2.0f * (float)M_PI * gen.freq * t);
        break;
    case SEG_RAMP:
        if (idx < gen.n_rise)                    v = gen.amp * (float)idx / gen.n_rise;
        else if (idx < gen.n_rise + gen.n_hold)  v = gen.amp;
        else                                     v = gen.amp * (float)(gen.len - idx) / gen.n_rise;
        break;
    case SEG_STEP:
    case SEG_RANDOM:
        v = gen.amp;
        break;
    case SEG_BANBAN:
        v = ((idx / gen.n_half) % 2 == 0) ? gen.amp : -gen.amp;
        break;
    default:
        v = 0.0f;
        break;
    }
    if (v > 100.0f)  v = 100.0f;
    if (v < -100.0f) v = -100.0f;
    return v;
}

// =====================================================================
//  CAN 通信
// =====================================================================
uint32_t make_id(uint8_t type, uint16_t data16, uint8_t target) {
    return ((uint32_t)type << 24) | ((uint32_t)data16 << 8) | target;
}

void can_send(uint32_t id, uint8_t* data) {
    CAN0.sendMsgBuf(id, 1, 8, data);
}

void motor_enable(uint8_t motor_id) {
    uint8_t d[8] = {0};
    can_send(make_id(TYPE_ENABLE, MASTER_ID, motor_id), d);
}

void motor_stop(uint8_t motor_id) {
    uint8_t d[8] = {0};
    can_send(make_id(TYPE_STOP, MASTER_ID, motor_id), d);
}

void write_param_float(uint8_t motor_id, uint16_t index, float value) {
    uint8_t d[8] = {0};
    d[0] = index & 0xFF;
    d[1] = (index >> 8) & 0xFF;
    memcpy(&d[4], &value, 4);
    can_send(make_id(TYPE_PARAM_WRITE, MASTER_ID, motor_id), d);
}

void write_param_u8(uint8_t motor_id, uint16_t index, uint8_t value) {
    uint8_t d[8] = {0};
    d[0] = index & 0xFF;
    d[1] = (index >> 8) & 0xFF;
    d[4] = value;
    can_send(make_id(TYPE_PARAM_WRITE, MASTER_ID, motor_id), d);
}

float uint_to_float(uint16_t x, float x_min, float x_max) {
    return (float)x * (x_max - x_min) / 65535.0f + x_min;
}

// 最新の受信値
float rear_vel    = 0.0f;
float rear_torque = 0.0f;
float rear_temp   = 0.0f;
bool  got_vel = false;
uint8_t fault_bits = 0;

void handle_frame(unsigned long raw_id, unsigned char len, unsigned char* b) {
    uint32_t id   = raw_id & 0x1FFFFFFF;
    uint8_t  type = (id >> 24) & 0x1F;
    uint8_t  src  = (id >> 8) & 0xFF;
    if (src != REAR_MOTOR_ID || len < 8) return;

    if (type == TYPE_FEEDBACK) {
        uint16_t spd_raw = ((uint16_t)b[2] << 8) | b[3];
        uint16_t trq_raw = ((uint16_t)b[4] << 8) | b[5];
        uint16_t tmp_raw = ((uint16_t)b[6] << 8) | b[7];
        rear_vel    = uint_to_float(spd_raw, V_MIN, V_MAX);
        rear_torque = uint_to_float(trq_raw, T_MIN, T_MAX);
        rear_temp   = tmp_raw / 10.0f;               // 0.1 ℃ 単位
        fault_bits  = (id >> 16) & 0x3F;
        got_vel     = true;
    }
}

void poll_can_once() {
    unsigned long rx_id;
    unsigned char len = 0;
    unsigned char buf[8];
    if (CAN0.checkReceive() == CAN_MSGAVAIL) {
        CAN0.readMsgBuf(&rx_id, &len, buf);
        handle_frame(rx_id, len, buf);
    }
}

void drain_can() {
    unsigned long rx_id;
    unsigned char len = 0;
    unsigned char buf[8];
    while (CAN0.checkReceive() == CAN_MSGAVAIL) {
        CAN0.readMsgBuf(&rx_id, &len, buf);   // 前の周期の遅れて届いた応答は捨てる
    }
}

void init_can() {
    if (CAN0.begin(MCP_ANY, CAN_1000KBPS, MCP_8MHZ) == CAN_OK) {
        CAN0.setMode(MCP_NORMAL);
    } else {
        M5.Display.fillScreen(TFT_RED);
        M5.Display.setTextColor(TFT_WHITE, TFT_RED);
        M5.Display.drawString("CAN init failed", 10, 10);
        while (1) delay(10);
    }
}

// =====================================================================
//  計測の状態
// =====================================================================
bool     measuring       = false;
bool     ps4_at_start    = false;
uint32_t sample_k        = 0;
uint32_t overrun_count   = 0;
uint32_t timeout_count   = 0;
uint32_t next_tick_us    = 0;

// 前回の結果（待機画面に表示）
bool     has_last        = false;
uint32_t last_samples    = 0;
uint32_t last_overruns   = 0;
uint32_t last_timeouts   = 0;
const char* last_reason  = "";

// =====================================================================
//  画面（待機中だけ描画。計測中は開始時に1回描くだけ）
// =====================================================================
struct Rect { int x, y, w, h; };
const Rect WAVE_BTN[WAVE_COUNT] = {
    {  5,  42, 100, 52}, {110,  42, 100, 52}, {215,  42, 100, 52},
    {  5,  99, 100, 52}, {110,  99, 100, 52}, {215,  99, 100, 52},
};
const Rect START_BTN = {5, 178, 310, 58};

bool in_rect(const Rect& r, int x, int y) {
    return x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h;
}

bool ps4_drawn_state = false;

void draw_idle_screen() {
    auto& d = M5.Display;
    d.fillScreen(TFT_BLACK);

    d.setTextDatum(top_left);
    d.setFont(&fonts::FreeSansBold9pt7b);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.drawString("ActuatorNet logger (rear)", 5, 4);

    d.setFont(&fonts::Font2);
    bool con = PS4.isConnected();
    ps4_drawn_state = con;
    d.setTextColor(con ? TFT_GREEN : TFT_DARKGREY, TFT_BLACK);
    d.drawString(con ? "PS4: connected" : "PS4: ---", 5, 24);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    char info[48];
    snprintf(info, sizeof(info), "100%% = %.1f rad/s", MAX_SPEED_RAD_S);
    d.drawString(info, 170, 24);

    d.setFont(&fonts::FreeSansBold9pt7b);
    d.setTextDatum(middle_center);
    for (int i = 0; i < WAVE_COUNT; i++) {
        const Rect& r = WAVE_BTN[i];
        bool sel = (i == selected_wave);
        uint16_t bg = sel ? TFT_BLUE : TFT_BLACK;
        d.fillRoundRect(r.x, r.y, r.w, r.h, 8, bg);
        d.drawRoundRect(r.x, r.y, r.w, r.h, 8, sel ? TFT_CYAN : TFT_DARKGREY);
        d.setTextColor(TFT_WHITE, bg);
        d.drawString(WAVE_LABELS[i], r.x + r.w / 2, r.y + r.h / 2);
    }

    d.setFont(&fonts::Font2);
    d.setTextDatum(top_left);
    d.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    if (has_last) {
        char buf[80];
        snprintf(buf, sizeof(buf), "last: %lu smp (%.1fs) late:%lu noresp:%lu %s",
                 (unsigned long)last_samples, last_samples * DT,
                 (unsigned long)last_overruns, (unsigned long)last_timeouts, last_reason);
        d.drawString(buf, 5, 157);
    } else {
        d.drawString("select wave, then press O or START", 5, 157);
    }

    d.fillRoundRect(START_BTN.x, START_BTN.y, START_BTN.w, START_BTN.h, 10, TFT_DARKGREEN);
    d.setFont(&fonts::FreeSansBold18pt7b);
    d.setTextDatum(middle_center);
    d.setTextColor(TFT_WHITE, TFT_DARKGREEN);
    d.drawString("START", START_BTN.x + START_BTN.w / 2, START_BTN.y + START_BTN.h / 2);
}

void draw_running_screen() {
    auto& d = M5.Display;
    d.fillScreen(TFT_MAROON);
    d.setTextDatum(middle_center);
    d.setTextColor(TFT_WHITE, TFT_MAROON);
    d.setFont(&fonts::FreeSansBold18pt7b);
    d.drawString("RECORDING", 160, 70);
    d.setFont(&fonts::FreeSansBold12pt7b);
    d.drawString(WAVE_LABELS[selected_wave], 160, 115);
    d.setFont(&fonts::Font2);
    d.drawString("X button / PS button / touch: STOP", 160, 170);
    d.drawString("(screen is not updated while recording)", 160, 195);
}

// =====================================================================
//  計測の開始・停止
// =====================================================================
void start_measurement() {
    draw_running_screen();                     // 計測中の描画はこの1回だけ
    gen_reset();
    sample_k      = 0;
    overrun_count = 0;
    timeout_count = 0;
    odom_x        = 0.0f;                      // 計測開始の位置を 0 にする
    guard_count   = 0;
    ps4_at_start  = PS4.isConnected();
    Serial.printf("#START,%s,%.3f,%lu\n", WAVE_NAMES[selected_wave],
                  MAX_SPEED_RAD_S, (unsigned long)(PERIOD_US / 1000));
    measuring    = true;
    next_tick_us = micros() + PERIOD_US;       // 描画にかかった時間を周期から外す
}

void stop_measurement(const char* reason) {
    measuring = false;
    write_param_float(REAR_MOTOR_ID, INDEX_SPD_REF, 0.0f);   // すぐに 0 指令
    Serial.printf("#STOP,%lu,%lu,%lu,%s,%lu\n", (unsigned long)sample_k,
                  (unsigned long)overrun_count, (unsigned long)timeout_count, reason,
                  (unsigned long)guard_count);
    has_last      = true;
    last_samples  = sample_k;
    last_overruns = overrun_count;
    last_timeouts = timeout_count;
    last_reason   = reason;
    draw_idle_screen();
    next_tick_us = micros() + PERIOD_US;
}

// =====================================================================
//  1 周期分の処理
// =====================================================================
void control_tick() {
    drain_can();

    float cmd_pct = measuring ? gen_next() : 0.0f;

    // --- 範囲ガード（全モード）---
    // 今の速度のまま ODOM_STOP_TIME_S 進んだ位置が範囲外で、指令がさらに外向きなら 0 にする
    bool guarded = false;
    if (measuring) {
        float x_stop = odom_x + motor_rad_s_to_mps(rear_vel) * ODOM_STOP_TIME_S;
        float v_cmd  = pct_to_mps(cmd_pct);
        bool out_pos = (x_stop >  ODOM_LIMIT_M) || (odom_x >  ODOM_LIMIT_M);
        bool out_neg = (x_stop < -ODOM_LIMIT_M) || (odom_x < -ODOM_LIMIT_M);
        if ((out_pos && v_cmd > 0) || (out_neg && v_cmd < 0)) {
            cmd_pct = 0.0f;
            guarded = true;
            guard_count++;
            if (gen.kind == SEG_RAMP || gen.kind == SEG_STEP) gen.i = gen.len;   // この区間は打ち切り
        }
    }

    float cmd_rad_s = cmd_pct / 100.0f * MAX_SPEED_RAD_S;

    got_vel = false;
    write_param_float(REAR_MOTOR_ID, INDEX_SPD_REF, cmd_rad_s);   // 応答（type 2）で角速度・トルク・温度が返る

    uint32_t t0 = micros();
    while (!got_vel && (micros() - t0) < CAN_TIMEOUT_US) {
        poll_can_once();
    }

    if (!measuring) return;

    odom_x += motor_rad_s_to_mps(rear_vel) * DT;   // 位置の積分

    float ax = 0, ay = 0, az = 0;
    M5.Imu.getAccel(&ax, &ay, &az);            // 単位は G
    const float G = 9.80665f;

    int flags = 0;
    if (!got_vel) flags |= 1;
    if (fault_bits) flags |= 4;
    if (guarded) flags |= 8;
    if (!got_vel) timeout_count++;

    char line[128];
    int n = snprintf(line, sizeof(line), "D,%lu,%.2f,%.4f,%.4f,%.1f,%.4f,%.4f,%.4f,%d\n",
                     (unsigned long)sample_k, cmd_pct, rear_vel, rear_torque, rear_temp,
                     ax * G, ay * G, az * G, flags);
    Serial.write((const uint8_t*)line, n);
    sample_k++;
}

// =====================================================================
//  入力（タッチ・PS4）
// =====================================================================
bool circle_prev = false;
bool cross_prev  = false;

void handle_inputs() {
    bool start_req = false;
    const char* stop_reason = nullptr;

    // --- タッチ ---
    auto t = M5.Touch.getDetail();
    if (t.wasPressed()) {
        if (measuring) {
            stop_reason = "touch";
        } else {
            for (int i = 0; i < WAVE_COUNT; i++) {
                if (in_rect(WAVE_BTN[i], t.x, t.y) && i != selected_wave) {
                    selected_wave = i;
                    draw_idle_screen();
                }
            }
            if (in_rect(START_BTN, t.x, t.y)) start_req = true;
        }
    }

    // --- PS4 ---
    bool con = PS4.isConnected();
    if (con) {
        bool circle_now = PS4.Circle();
        bool cross_now  = PS4.Cross();
        if (circle_now && !circle_prev && !measuring) start_req = true;
        if (cross_now && measuring)                   stop_reason = "cross";
        if (PS4.PSButton() && measuring)              stop_reason = "ps";
        circle_prev = circle_now;
        cross_prev  = cross_now;
    } else {
        circle_prev = false;
        cross_prev  = false;
        if (measuring && ps4_at_start) stop_reason = "ps4_lost";   // 開始時に繋がっていたのに切れた
    }

    if (measuring && stop_reason) {
        stop_measurement(stop_reason);
    } else if (!measuring && start_req) {
        start_measurement();
    } else if (!measuring && con != ps4_drawn_state) {
        draw_idle_screen();                        // 待機中のみ接続表示を更新
    }
}

// =====================================================================
void setup() {
    auto cfg = M5.config();
    M5.begin(cfg);
    Serial.begin(SERIAL_BAUD);

    deck_init_levels(sine_amp_deck, SINE_AMP_STEP, SINE_AMP_MAX);
    deck_init_list(sine_freq_deck, SINE_FREQS, sizeof(SINE_FREQS) / sizeof(SINE_FREQS[0]));
    deck_init_levels(ramp_amp_deck, RAMP_AMP_STEP, RAMP_AMP_MAX);
    deck_init_levels(step_amp_deck, STEP_AMP_STEP, STEP_AMP_MAX);

    PS4.begin(PS4_MAC);
    init_can();
    delay(500);

    // 停止 → 速度モードに設定 → 有効化 → 0 指令
    motor_stop(REAR_MOTOR_ID);
    delay(50);
    write_param_u8(REAR_MOTOR_ID, INDEX_RUN_MODE, RUN_MODE_SPEED);
    delay(50);
    motor_enable(REAR_MOTOR_ID);
    delay(50);
    write_param_float(REAR_MOTOR_ID, INDEX_SPD_REF, 0.0f);
    delay(50);

    Serial.println("#READY");
    draw_idle_screen();
    next_tick_us = micros() + PERIOD_US;
}

void loop() {
    uint32_t now = micros();
    if ((int32_t)(now - next_tick_us) < 0) return;      // 次の周期まで待つ

    // 処理が間に合わず周期を飛ばした場合：波形とサンプル番号も進めておく
    uint32_t late = now - next_tick_us;
    if (late >= PERIOD_US) {
        uint32_t missed = late / PERIOD_US;
        if (measuring) {
            for (uint32_t i = 0; i < missed; i++) gen_next();
            sample_k      += missed;
            overrun_count += missed;
        }
        next_tick_us += missed * PERIOD_US;
    }
    next_tick_us += PERIOD_US;

    control_tick();
    M5.update();
    handle_inputs();
}