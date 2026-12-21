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

constexpr const char* kDefaultDevice = "/dev/serial0";
constexpr int kDefaultBaud = 115200;

volatile sig_atomic_t g_running = 1;

void onSignal(int) { g_running = 0; }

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

class SerialPort {
public:
    SerialPort() = default;
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    ~SerialPort() { close(); }

    bool open(const std::string& device, int baud) {
        close();

        const speed_t speed = toBaudFlag(baud);
        if (speed == 0) {
            std::cerr << "未対応のボーレートです: " << baud << std::endl;
            return false;
        }

        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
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

        cfmakeraw(&tty);
        cfsetispeed(&tty, speed);
        cfsetospeed(&tty, speed);

        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;
        tty.c_cflag &= ~PARENB;
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~CRTSCTS;
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 1;  // 0.1 秒

        if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
            std::cerr << "通信設定に失敗しました: " << std::strerror(errno) << std::endl;
            close();
            return false;
        }

        tcflush(fd_, TCIOFLUSH);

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

    bool writeAll(const std::string& text) {
        if (!isOpen()) {
            return false;
        }

        std::size_t offset = 0;
        while (offset < text.size()) {
            const ssize_t written = ::write(fd_, text.data() + offset, text.size() - offset);
            if (written < 0) {
                if (errno == EINTR) {
                    continue;
                }
                std::cerr << "送信に失敗しました: " << std::strerror(errno) << std::endl;
                return false;
            }
            offset += static_cast<std::size_t>(written);
        }
        return true;
    }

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
                return true;
            }
            std::cerr << "受信に失敗しました: " << std::strerror(errno) << std::endl;
            return false;
        }
        if (n == 0) {
            return true;
        }
        out.assign(buffer, buffer + n);
        return true;
    }

private:
    int fd_ = -1;
    std::string device_;
    int baud_ = kDefaultBaud;
};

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

std::string makeReply(const std::string& line) {
    if (line == "PING") {
        return "PONG";
    }
    if (line == "STATUS") {
        return "OK raspberry_pi_serial";
    }
    return "ECHO " + line;
}

}  // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    const std::string device = (argc >= 2) ? argv[1] : kDefaultDevice;
    const int baud = (argc >= 3) ? std::atoi(argv[2]) : kDefaultBaud;

    SerialPort serial;
    if (!serial.open(device, baud)) {
        std::cerr << "シリアルコンソールを無効にし、enable_uart=1 を確認してください。" << std::endl;
        return 1;
    }

    std::cout << "待機中: " << serial.device() << "  " << serial.baud() << " 8N1" << std::endl;
    serial.writeLine("READY raspberry_pi_serial");

    std::string pending;
    while (g_running) {
        std::string chunk;
        if (!serial.readSome(chunk)) {
            break;
        }
        if (chunk.empty()) {
            continue;
        }

        pending += chunk;
        std::size_t pos = 0;
        while ((pos = pending.find('\n')) != std::string::npos) {
            const std::string line = trim(pending.substr(0, pos));
            pending.erase(0, pos + 1);
            if (line.empty()) {
                continue;
            }

            std::cout << "[RX] " << line << std::endl;
            const std::string reply = makeReply(line);
            if (!serial.writeLine(reply)) {
                g_running = 0;
                break;
            }
            std::cout << "[TX] " << reply << std::endl;
        }
    }

    serial.close();
    std::cout << "終了しました。" << std::endl;
    return 0;
}
