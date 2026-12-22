// Raspberry Pi 側のシリアル通信プログラム
// /dev/serial0 を 115200 8N1 で開き、受信した行に応答する
//
// ビルド:
//   g++ -std=c++17 -O2 -o raspberry_pi_serial raspberry_pi_serial.cpp
// 実行:
//   ./raspberry_pi_serial
//   ./raspberry_pi_serial /dev/serial0 115200

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

namespace {

constexpr const char* kDefaultDevice = "/dev/serial0";  // 既定のシリアルデバイス
constexpr int kDefaultBaud = 115200;                    // 既定のボーレート

volatile sig_atomic_t g_running = 1;  // 0 になると受信ループを止める

// Ctrl+C / SIGTERM でループを止める
void onSignal(int) { g_running = 0; }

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

// シリアルポートを開閉し、文字列を送受信する
class SerialPort {
public:
    SerialPort() = default;
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    ~SerialPort() { close(); }

    // デバイスを開き、8N1・フロー制御なしに設定する
    bool open(const std::string& device, int baud) {
        close();

        const speed_t speed = toBaudFlag(baud);
        if (speed == 0) {
            std::cerr << "未対応のボーレートです: " << baud << std::endl;
            return false;
        }

        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);  // 読み書き両用、制御端末にしない
        if (fd_ < 0) {
            std::cerr << "ポートを開けません: " << device << " (" << std::strerror(errno) << ")"
                      << std::endl;
            return false;
        }

        termios tty{};
        if (tcgetattr(fd_, &tty) != 0) {
            std::cerr << "現在の通信設定を取得できません: " << std::strerror(errno) << std::endl;
            close();
            return false;
        }

        cfmakeraw(&tty);           // 生のバイト列として扱う
        cfsetispeed(&tty, speed);  // 受信ボーレート
        cfsetospeed(&tty, speed);  // 送信ボーレート

        tty.c_cflag |= (CLOCAL | CREAD);  // モデム制御を無視し、受信を有効にする
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;       // データ 8 ビット
        tty.c_cflag &= ~PARENB;   // パリティなし
        tty.c_cflag &= ~CSTOPB;   // ストップビット 1
        tty.c_cflag &= ~CRTSCTS;  // RTS/CTS フロー制御なし
        tty.c_cc[VMIN] = 0;       // 最低受信バイト数。0 なら待たずに戻る
        tty.c_cc[VTIME] = 1;      // 0.1 秒

        if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
            std::cerr << "通信設定に失敗しました: " << std::strerror(errno) << std::endl;
            close();
            return false;
        }

        tcflush(fd_, TCIOFLUSH);  // 開いた直後の残りデータを捨てる

        const int flags = fcntl(fd_, F_GETFL, 0);
        if (flags >= 0) {
            fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);  // 以降はブロッキング読み出し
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

    bool isOpen() const { return fd_ >= 0; }              // ポートが開いているか
    const std::string& device() const { return device_; } // 開いているデバイス名
    int baud() const { return baud_; }                    // 設定したボーレート

    // 文字列を最後まで書き込む
    bool writeAll(const std::string& text) {
        if (!isOpen()) {
            return false;
        }

        std::size_t offset = 0;
        while (offset < text.size()) {
            const ssize_t written = ::write(fd_, text.data() + offset, text.size() - offset);
            if (written < 0) {
                if (errno == EINTR) {
                    continue;  // シグナルで中断されたら再試行
                }
                std::cerr << "送信に失敗しました: " << std::strerror(errno) << std::endl;
                return false;
            }
            offset += static_cast<std::size_t>(written);  // 書けた分だけ進める
        }
        return true;
    }

    // 末尾に改行を付けて送る
    bool writeLine(const std::string& text) { return writeAll(text + "\n"); }

    // 1 バイト以上読めたら true。タイムアウトは空文字で true。切断は false。
    bool readSome(std::string& out) {
        out.clear();
        if (!isOpen()) {
            return false;
        }

        char buffer[256];
        const ssize_t n = ::read(fd_, buffer, sizeof(buffer));
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN) {
                return true;  // 一時的に読めないだけ
            }
            std::cerr << "受信に失敗しました: " << std::strerror(errno) << std::endl;
            return false;
        }
        if (n == 0) {
            return true;  // タイムアウト。データなし
        }
        out.assign(buffer, buffer + n);  // 読めたバイトを返す
        return true;
    }

private:
    int fd_ = -1;                 // シリアルのファイルディスクリプタ。未オープンは -1
    std::string device_;          // 開いているデバイス名
    int baud_ = kDefaultBaud;     // 設定したボーレート
};

// 前後の空白と改行を除く
std::string trim(std::string value) {
    while (!value.empty() && (value.back() == '\r' || value.back() == '\n' || value.back() == ' ')) {
        value.pop_back();
    }
    std::size_t start = 0;
    while (start < value.size() && (value[start] == ' ' || value[start] == '\t')) {
        ++start;
    }
    return value.substr(start);
}

// 受信行に対する応答を作る
std::string makeReply(const std::string& line) {
    if (line == "PING") {
        return "PONG";  // 疎通確認
    }
    if (line == "STATUS") {
        return "OK raspberry_pi_serial";  // 動作確認
    }
    return "ECHO " + line;  // それ以外は受け取った行を返す
}

}  // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, onSignal);   // Ctrl+C
    std::signal(SIGTERM, onSignal);  // 終了要求

    const std::string device = (argc >= 2) ? argv[1] : kDefaultDevice;           // 第1引数はデバイス名
    const int baud = (argc >= 3) ? std::atoi(argv[2]) : kDefaultBaud;            // 第2引数はボーレート

    SerialPort serial;
    if (!serial.open(device, baud)) {
        std::cerr << "シリアルコンソールを無効にし、enable_uart=1 を確認してください。" << std::endl;
        return 1;
    }

    std::cout << "待機中: " << serial.device() << "  " << serial.baud() << " 8N1" << std::endl;
    serial.writeLine("READY raspberry_pi_serial");  // 起動したことを相手へ知らせる

    std::string pending;  // 改行が来るまでためておく受信バッファ
    while (g_running) {
        std::string chunk;
        if (!serial.readSome(chunk)) {
            break;  // 受信エラー
        }
        if (chunk.empty()) {
            continue;  // タイムアウト
        }

        pending += chunk;
        std::size_t pos = 0;
        while ((pos = pending.find('\n')) != std::string::npos) {
            const std::string line = trim(pending.substr(0, pos));  // 1行取り出す
            pending.erase(0, pos + 1);
            if (line.empty()) {
                continue;  // 空行は無視
            }

            std::cout << "[RX] " << line << std::endl;
            const std::string reply = makeReply(line);
            if (!serial.writeLine(reply)) {
                g_running = 0;  // 送信失敗でループを止める
                break;
            }
            std::cout << "[TX] " << reply << std::endl;
        }
    }

    serial.close();
    std::cout << "終了しました。" << std::endl;
    return 0;
}
