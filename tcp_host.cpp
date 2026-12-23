// 表示部の確認用クライアント
// 制御データベース（ラズパイの main）へ get_meas_data を送り、req_meas_data を表示する
//
// ビルド (Windows):
//   g++ -std=c++17 tcp_host.cpp -o tcp_host -lws2_32
// ビルド (Linux):
//   g++ -std=c++17 tcp_host.cpp -o tcp_host
// 実行:
//   tcp_host 192.168.0.10
//   tcp_host 192.168.0.10 5000

#include <atomic>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

#ifdef _WIN32
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0601
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#else
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace {

constexpr int kDefaultPort = 5000;
std::atomic<bool> g_running{true};

void onSignal(int) { g_running.store(false); }

#ifdef _WIN32
using socket_t = SOCKET;
const socket_t kInvalidSocket = INVALID_SOCKET;
void closeSocket(socket_t fd) { closesocket(fd); }
#else
using socket_t = int;
const socket_t kInvalidSocket = -1;
void closeSocket(socket_t fd) { ::close(fd); }
#endif

std::string lastError() {
#ifdef _WIN32
    return "WSA " + std::to_string(WSAGetLastError());
#else
    return std::strerror(errno);
#endif
}

// 1 回要求して、改行までの応答を返す
bool requestOnce(socket_t fd, std::string& response) {
    const char request[] = "{\"type\":\"get_meas_data\"}\n";
    std::size_t offset = 0;
    while (offset < sizeof(request) - 1) {
        const int n = ::send(fd, request + offset, static_cast<int>(sizeof(request) - 1 - offset), 0);
        if (n <= 0) {
            std::cerr << "送信に失敗しました: " << lastError() << std::endl;
            return false;
        }
        offset += static_cast<std::size_t>(n);
    }

    response.clear();
    char chunk[2048];
    while (g_running.load() && response.find('\n') == std::string::npos) {
        const int n = ::recv(fd, chunk, sizeof(chunk), 0);
        if (n < 0) {
            std::cerr << "受信に失敗しました: " << lastError() << std::endl;
            return false;
        }
        if (n == 0) {
            return false;
        }
        response.append(chunk, chunk + n);
        if (response.size() > 1024 * 1024) {
            return false;
        }
    }
    return true;
}

void printUsage(const char* exe) {
    std::cout << "使い方:\n"
              << "  " << exe << " <制御データベースのIP> [ポート]\n"
              << "\n"
              << "1 秒ごとに get_meas_data を送り、req_meas_data を表示する。\n"
              << "終了は Ctrl+C\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    if (argc < 2 || std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help") {
        printUsage(argv[0]);
        return argc < 2 ? 1 : 0;
    }

    const std::string host = argv[1];
    int port = kDefaultPort;
    if (argc >= 3) {
        port = std::atoi(argv[2]);
        if (port <= 0 || port > 65535) {
            std::cerr << "ポートが不正です。" << std::endl;
            return 1;
        }
    }

#ifdef _WIN32
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        std::cerr << "Winsock を初期化できません。" << std::endl;
        return 1;
    }
#endif

    const socket_t fd = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd == kInvalidSocket) {
        std::cerr << "ソケットを作れません: " << lastError() << std::endl;
#ifdef _WIN32
        WSACleanup();
#endif
        return 1;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
        std::cerr << "IP アドレスが不正です: " << host << std::endl;
        closeSocket(fd);
#ifdef _WIN32
        WSACleanup();
#endif
        return 1;
    }
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "接続できません: " << host << ":" << port << " (" << lastError() << ")" << std::endl;
        closeSocket(fd);
#ifdef _WIN32
        WSACleanup();
#endif
        return 1;
    }

    std::cout << "接続: " << host << ":" << port << std::endl;
    while (g_running.load()) {
        std::string response;
        if (!requestOnce(fd, response)) {
            break;
        }
        std::cout << response << std::flush;
#ifdef _WIN32
        Sleep(1000);
#else
        ::sleep(1);
#endif
    }

    closeSocket(fd);
#ifdef _WIN32
    WSACleanup();
#endif
    std::cout << "終了しました。" << std::endl;
    return 0;
}
