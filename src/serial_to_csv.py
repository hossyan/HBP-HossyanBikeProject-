"""
M5Stack Core2（actuator_logger.cpp）から送られてくる値を CSV に保存するスクリプト

使い方
  1. 下の「設定」を書き換える（ポート名・ファイル名など）
  2. このファイルを実行する（VS Code の実行ボタン、または python serial_to_csv.py）
  3. M5Stack で波形を選び、PS4 の ○ か画面の START で計測開始
     × / PS ボタン / 画面タッチで停止 → 1 回の計測が 1 つの CSV になる
  4. 続けて何回でも計測できる。終わるときは Ctrl+C

必要なパッケージ: pip install pyserial
"""

# =====================================================================
#  ★ 設定（ここを書き換えてください）
# =====================================================================
PORT = "COM6"            # デバイスマネージャーの「ポート (COM と LPT)」で確認
BAUD = 921600            # ファーム側の SERIAL_BAUD と同じ値にする

FILE_NAME = "step_ground_load"  # 保存するファイル名（.csv は不要）
                          # 空文字 "" にすると "train_<波形名>" になる（例: train_sine）
SAVE_DIR = "data"         # 保存先フォルダ（なければ作る）

SPLIT_ON_GAP = True       # 途中でサンプルが抜けたら、別ファイルに分ける（README 5.2 のルール 2）
# =====================================================================

import os
import sys
import time

try:
    import serial
except ImportError:
    print("pyserial が入っていません。 pip install pyserial を実行してください。")
    sys.exit(1)

DT_DEFAULT = 0.01        # 周期 [s]。実際には M5Stack の #START 行に書かれた周期を使う
HEADER = "t,rear_cmd,rear_vel,rear_torque,rear_temp,acc_x,acc_y,acc_z,flags\n"


def unique_path(base_name):
    """同名ファイルがあれば _01, _02 ... を付けて、上書きしないパスを返す"""
    os.makedirs(SAVE_DIR, exist_ok=True)
    path = os.path.join(SAVE_DIR, base_name + ".csv")
    if not os.path.exists(path):
        return path
    i = 1
    while True:
        path = os.path.join(SAVE_DIR, f"{base_name}_{i:02d}.csv")
        if not os.path.exists(path):
            return path
        i += 1


class Recorder:
    """シリアルの 1 行ずつを受け取り、CSV に書き込む"""

    def __init__(self):
        self.file = None
        self.path = None
        self.base_name = None
        self.k0 = None          # このファイルの最初のサンプル番号
        self.prev_k = None
        self.rows = 0
        self.flag_rows = 0
        self.warned_no_start = False
        self.saved_files = []
        self.dt = DT_DEFAULT

    # --- ファイル操作 ---
    def open_file(self):
        self.path = unique_path(self.base_name)
        self.file = open(self.path, "w", newline="", encoding="utf-8")
        self.file.write(HEADER)
        self.k0 = None
        self.prev_k = None
        self.rows = 0
        self.flag_rows = 0
        print(f"\n[記録開始] {self.path}")

    def close_file(self, note=""):
        if self.file is None:
            return
        self.file.close()
        sec = self.rows * self.dt
        msg = f"\n[保存] {self.path}  {self.rows} 行（{sec:.1f} s）"
        if self.flag_rows:
            msg += f"  ※応答なし・故障フラグの行: {self.flag_rows}"
        if note:
            msg += f"  {note}"
        print(msg)
        if self.rows == 0:
            os.remove(self.path)     # 空のファイルは残さない
            print("  （データが 0 行だったので削除しました）")
        else:
            self.saved_files.append(self.path)
        self.file = None

    # --- 1 行の処理 ---
    def handle_line(self, line):
        line = line.strip()
        if not line:
            return

        if line.startswith("#START"):
            parts = line.split(",")
            wave = parts[1] if len(parts) > 1 else "unknown"
            speed = parts[2] if len(parts) > 2 else "?"
            try:
                self.dt = float(parts[3]) / 1000.0
            except (IndexError, ValueError):
                self.dt = DT_DEFAULT
            self.close_file("（STOP を受け取る前に次の計測が始まりました）")
            self.base_name = FILE_NAME if FILE_NAME else f"train_{wave}"
            print(f"\n波形: {wave} / 100% = {speed} rad/s / 周期 {self.dt * 1000:.0f} ms")
            self.open_file()
            return

        if line.startswith("#STOP"):
            parts = line.split(",")
            note = ""
            if len(parts) >= 5:
                note = (f"停止理由: {parts[4]} / 周期遅れ: {parts[2]} / "
                        f"CAN応答なし: {parts[3]}")
            self.close_file(note)
            print("次の計測を待っています（終了は Ctrl+C）")
            return

        if line.startswith("#"):
            print(f"[M5] {line}")
            return

        if line.startswith("D,"):
            if self.file is None:
                if not self.warned_no_start:
                    print("計測の途中から受信しました。次の START から記録します。")
                    self.warned_no_start = True
                return
            self.write_data(line)

    def write_data(self, line):
        parts = line.split(",")
        if len(parts) != 10:
            return                    # 壊れた行は捨てる
        try:
            k = int(parts[1])
            values = [float(v) for v in parts[2:9]]
            flags = int(parts[9])
        except ValueError:
            return

        if self.prev_k is not None and k != self.prev_k + 1:
            lost = k - self.prev_k - 1
            print(f"\n[警告] サンプルが {lost} 個抜けました（k={self.prev_k}→{k}）")
            if SPLIT_ON_GAP:
                self.close_file("（抜けがあったので分割）")
                self.open_file()

        if self.k0 is None:
            self.k0 = k
        t = (k - self.k0) * self.dt
        self.prev_k = k

        cmd, vel, trq, temp, ax, ay, az = values
        self.file.write(f"{t:.2f},{cmd:.2f},{vel:.4f},{trq:.4f},{temp:.1f},"
                        f"{ax:.4f},{ay:.4f},{az:.4f},{flags}\n")
        self.rows += 1
        if flags:
            self.flag_rows += 1
        if self.rows % max(1, round(1.0 / self.dt)) == 0:     # 約1秒ごと
            self.file.flush()
            print(f"\r  記録中: {self.rows} 行（{self.rows * self.dt:.0f} s）", end="", flush=True)


def open_serial():
    ser = serial.Serial()
    ser.port = PORT
    ser.baudrate = BAUD
    ser.timeout = 0.5
    # ポートを開いたときに M5Stack が再起動しないようにする
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def main():
    print(f"{PORT} を {BAUD} bps で開きます...")
    try:
        ser = open_serial()
    except serial.SerialException as e:
        print(f"ポートを開けませんでした: {e}")
        print("PORT の値、ケーブル、Arduino IDE などのシリアルモニタが開いていないかを確認してください。")
        return

    rec = Recorder()
    print("接続しました。M5Stack で計測を開始してください（終了は Ctrl+C）")
    buf = b""
    try:
        while True:
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                rec.handle_line(raw.decode("ascii", errors="ignore"))
    except KeyboardInterrupt:
        print("\n終了します")
    except serial.SerialException as e:
        print(f"\nシリアル通信が切れました: {e}")
    finally:
        rec.close_file("（計測途中で終了）" if rec.file else "")
        ser.close()
        if rec.saved_files:
            print("保存したファイル:")
            for p in rec.saved_files:
                print("  " + p)


if __name__ == "__main__":
    main()