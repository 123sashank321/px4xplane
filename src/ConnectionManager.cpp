#include "ConnectionManager.h"
#include "MAVLinkManager.h"
#if IBM
#include <winsock2.h>
#include <ws2tcpip.h> // For inet_pton
#pragma comment(lib, "Ws2_32.lib")
#endif
#if LIN || APL
#include <unistd.h>
#include <fcntl.h>      // For fcntl(), F_GETFL, F_SETFL, O_NONBLOCK
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <termios.h>

#endif
#include "XPLMUtilities.h"
#include <cstring>
#include <cstdio>
#include <string>
#include <errno.h> 
#include <algorithm>


#include <fstream>
#include <sstream>
#include "DataRefManager.h"
#include <ConfigManager.h>

static bool connected = false;
bool ConnectionManager::serialLink = false;
std::map<int, int> ConnectionManager::motorMappings;
SocketHandle ConnectionManager::sockfd = INVALID_SOCKET_HANDLE;
SocketHandle ConnectionManager::newsockfd = INVALID_SOCKET_HANDLE;
SocketHandle ConnectionManager::onboardUdpSocket = INVALID_SOCKET_HANDLE;

int ConnectionManager::sitlPort = 4560;
std::string ConnectionManager::status = "Disconnected";
std::string ConnectionManager::lastMessage = "";
std::string ConnectionManager::peerEndpoint = "";
ByteSendQueue ConnectionManager::pendingSendQueue(64 * 1024);

namespace {

std::string socketErrorString() {
    char buf[160];
#if IBM
    snprintf(buf, sizeof(buf), "Windows socket error %d", WSAGetLastError());
#else
    snprintf(buf, sizeof(buf), "%s", strerror(errno));
#endif
    return std::string(buf);
}

bool socketWouldBlock() {
#if IBM
    const int err = WSAGetLastError();
    return err == WSAEWOULDBLOCK;
#else
    return errno == EWOULDBLOCK || errno == EAGAIN;
#endif
}

bool setSocketNonBlocking(SocketHandle socketFd, const char* label) {
#if IBM
    u_long mode = 1;  // 1 = non-blocking, 0 = blocking
    if (ioctlsocket(socketFd, FIONBIO, &mode) != 0) {
        std::string msg = std::string("px4xplane: Error setting ") + label +
            " socket to non-blocking mode: " + socketErrorString() + "\n";
        XPLMDebugString(msg.c_str());
        return false;
    }
#elif LIN || APL
    int flags = fcntl(socketFd, F_GETFL, 0);
    if (flags < 0 || fcntl(socketFd, F_SETFL, flags | O_NONBLOCK) < 0) {
        std::string msg = std::string("px4xplane: Error setting ") + label +
            " socket to non-blocking mode: " + socketErrorString() + "\n";
        XPLMDebugString(msg.c_str());
        return false;
    }
#endif
    return true;
}

bool configureConnectedSocket(SocketHandle socketFd) {
    if (!setSocketNonBlocking(socketFd, "PX4 connection")) {
        return false;
    }

    int enabled = 1;
    if (setsockopt(socketFd, IPPROTO_TCP, TCP_NODELAY,
                   reinterpret_cast<const char*>(&enabled), sizeof(enabled)) < 0) {
        XPLMDebugString("px4xplane: Warning - could not set TCP_NODELAY on PX4 connection\n");
    }

#if APL && defined(SO_NOSIGPIPE)
    if (setsockopt(socketFd, SOL_SOCKET, SO_NOSIGPIPE,
                   reinterpret_cast<const char*>(&enabled), sizeof(enabled)) < 0) {
        XPLMDebugString("px4xplane: Warning - could not set SO_NOSIGPIPE on PX4 connection\n");
    }
#endif

    return true;
}

std::string endpointString(const sockaddr_in& addr) {
    char host[INET_ADDRSTRLEN] = {0};
    const char* converted = inet_ntop(AF_INET, &addr.sin_addr, host, sizeof(host));
    if (!converted) {
        snprintf(host, sizeof(host), "unknown");
    }

    char endpoint[128];
    snprintf(endpoint, sizeof(endpoint), "%s:%u", host, ntohs(addr.sin_port));
    return std::string(endpoint);
}

} // namespace

#if IBM
bool ConnectionManager::initializeWinSock() {
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        XPLMDebugString("px4xplane: Could not initialize Winsock.\n");
        return false;
    }
    return true;
}
#endif


void ConnectionManager::setupServerSocket() {
    XPLMDebugString("px4xplane: Setting up server socket...\n");

    if (sockfd != INVALID_SOCKET_HANDLE || connected) {
        XPLMDebugString("px4xplane: Server socket already set up or connected, aborting new setup attempt.\n");
        return;
    }

    sockfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd == INVALID_SOCKET_HANDLE) {
        XPLMDebugString("px4xplane: Error opening socket.\n");
        status = "Socket Error";
        setLastMessage("Failed to create socket. System error.");
        XPLMSpeakString("Socket creation failed");
        return;
    }

    // CRITICAL FIX (January 2025): Allow immediate port reuse after disconnect
    // Without this, port 4560 enters TIME_WAIT state and remains unavailable for 30-60s
    // This caused "nothing happens" bug when user tried to reconnect quickly
    int reuse = 1;
    if (setsockopt(sockfd, SOL_SOCKET, SO_REUSEADDR,
                   (const char*)&reuse, sizeof(reuse)) < 0) {
        XPLMDebugString("px4xplane: Warning - could not set SO_REUSEADDR\n");
        // Continue anyway - not critical enough to abort
    }

    sockaddr_in serv_addr{};
    serv_addr.sin_family = AF_INET;
    serv_addr.sin_addr.s_addr = INADDR_ANY;
    serv_addr.sin_port = htons(sitlPort);

    if (bind(sockfd, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) < 0) {
        XPLMDebugString("px4xplane: Error on binding port 4560.\n");

        // UX FIX: Notify user of error instead of silent failure
        status = "Bind Error";
        setLastMessage("Failed to bind port 4560. Port may be in use by another program.");
        XPLMSpeakString("Port bind failed");

        closeSocket(sockfd);
        sockfd = INVALID_SOCKET_HANDLE;
        return;
    }

    if (listen(sockfd, 5) < 0) {
        XPLMDebugString("px4xplane: Error on listen.\n");
        closeSocket(sockfd);
        return;
    }

    // CRITICAL FIX (January 2025): Make socket non-blocking
    // BEFORE: accept() was blocking → X-Plane froze until PX4 connected
    // AFTER: Non-blocking socket → poll in flight loop → no freezing
    if (!setSocketNonBlocking(sockfd, "listening")) {
        closeSocket(sockfd);
        return;
    }

    // UX FIX (January 2025): Update status for user visibility
    status = "Waiting for PX4 SITL on TCP 4560...";
    setLastMessage("Server socket ready on port 4560. Start PX4 SITL to connect.");

    XPLMDebugString("px4xplane: Server socket ready on port 4560, waiting for PX4 SITL to connect...\n");
    XPLMSpeakString("Waiting for PX4 connection");  // Audio feedback

    // NOTE: Don't call acceptConnection() here anymore - poll in flight loop instead

}


/**
 * @brief HITL: open the serial port of a real PX4 autopilot (USB CDC or UART).
 *
 * The autopilot must run with SYS_HITL=1. It then streams HIL_ACTUATOR_CONTROLS on the
 * link and takes HIL_SENSOR/HIL_GPS from it, exactly like the SITL TCP link.
 */
bool ConnectionManager::openSerial(const std::string& device, int baud) {
    if (connected || sockfd != INVALID_SOCKET_HANDLE || newsockfd != INVALID_SOCKET_HANDLE) {
        return false;
    }
    XPLMDebugString(("px4xplane: Opening HITL serial port " + device + " at " + std::to_string(baud) + " baud\n").c_str());

#if IBM
    const std::string path = device.rfind("\\\\.\\", 0) == 0 ? device : "\\\\.\\" + device;  // COM10+ need the \\.\ prefix
    HANDLE h = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    bool ok = h != INVALID_HANDLE_VALUE;
    if (ok) {
        DCB dcb{};
        dcb.DCBlength = sizeof(dcb);
        ok = GetCommState(h, &dcb) != 0;
        dcb.BaudRate = static_cast<DWORD>(baud);
        dcb.ByteSize = 8;
        dcb.Parity = NOPARITY;
        dcb.StopBits = ONESTOPBIT;
        dcb.fBinary = TRUE;
        dcb.fParity = FALSE;
        dcb.fOutxCtsFlow = FALSE;
        dcb.fOutxDsrFlow = FALSE;
        dcb.fOutX = FALSE;
        dcb.fInX = FALSE;
        dcb.fDtrControl = DTR_CONTROL_ENABLE;  // PX4 USB CDC only talks once DTR is set
        dcb.fRtsControl = RTS_CONTROL_ENABLE;
        COMMTIMEOUTS timeouts{};
        timeouts.ReadIntervalTimeout = MAXDWORD;   // ReadFile returns at once with what is buffered
        timeouts.WriteTotalTimeoutConstant = 20;   // short write stall, rest stays queued
        ok = ok && SetCommState(h, &dcb) && SetCommTimeouts(h, &timeouts) &&
            PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
        if (!ok) CloseHandle(h);
    }
    if (!ok) {
        status = "Serial Error";
        setLastMessage("Cannot open " + device + ": " + socketErrorString());
        XPLMDebugString(("px4xplane: HITL serial open failed: " + socketErrorString() + "\n").c_str());
        XPLMSpeakString("Serial port failed");
        return false;
    }
    newsockfd = reinterpret_cast<SocketHandle>(h);
#else
    speed_t speed = B115200;
    switch (baud) {
    case 57600: speed = B57600; break;
    case 115200: speed = B115200; break;
    case 230400: speed = B230400; break;
#ifdef B460800
    case 460800: speed = B460800; break;
#endif
#ifdef B921600
    case 921600: speed = B921600; break;
#endif
#ifdef B1500000
    case 1500000: speed = B1500000; break;
#endif
#ifdef B3000000
    case 3000000: speed = B3000000; break;
#endif
    default:
        // ponytail: fixed termios table; macOS needs IOSSIOSPEED for >230400 on real UARTs. USB CDC ignores baud.
        XPLMDebugString("px4xplane: Unsupported HITL baud rate, using 115200 (USB CDC ignores it)\n");
    }

    const int fd = open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    termios tio{};
    bool ok = fd >= 0 && tcgetattr(fd, &tio) == 0;
    if (ok) {
        cfmakeraw(&tio);
        tio.c_cflag |= CLOCAL | CREAD;
        tio.c_cflag &= ~CRTSCTS;
        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 0;
        ok = cfsetispeed(&tio, speed) == 0 && cfsetospeed(&tio, speed) == 0 &&
            tcsetattr(fd, TCSANOW, &tio) == 0;
        tcflush(fd, TCIOFLUSH);
    }
    if (!ok) {
        const std::string error = socketErrorString();
        if (fd >= 0) close(fd);
        status = "Serial Error";
        setLastMessage("Cannot open " + device + ": " + error +
            (errno == EACCES ? " (add your user to the dialout group)" : ""));
        XPLMDebugString(("px4xplane: HITL serial open failed: " + error + "\n").c_str());
        XPLMSpeakString("Serial port failed");
        return false;
    }
    newsockfd = fd;
#endif

    serialLink = true;
    peerEndpoint = device;
    pendingSendQueue.clear();
    onConnected();
    return true;
}

bool ConnectionManager::isSerialLink() {
    return serialLink;
}

int ConnectionManager::rawSend(const uint8_t* buffer, int len) {
    if (serialLink) {
#if IBM
        DWORD written = 0;
        return WriteFile(reinterpret_cast<HANDLE>(newsockfd), buffer, static_cast<DWORD>(len), &written, nullptr)
            ? static_cast<int>(written) : -1;
#else
        return static_cast<int>(write(newsockfd, buffer, static_cast<size_t>(len)));
#endif
    }
    int sendFlags = 0;
#if (LIN || APL) && defined(MSG_NOSIGNAL)
    sendFlags = MSG_NOSIGNAL;
#endif
    return send(newsockfd, reinterpret_cast<const char*>(buffer), len, sendFlags);
}

int ConnectionManager::rawRecv(uint8_t* buffer, int len) {
    if (serialLink) {
#if IBM
        DWORD got = 0;
        return ReadFile(reinterpret_cast<HANDLE>(newsockfd), buffer, static_cast<DWORD>(len), &got, nullptr)
            ? static_cast<int>(got) : -1;
#else
        return static_cast<int>(read(newsockfd, buffer, static_cast<size_t>(len)));
#endif
    }
    return recv(newsockfd, reinterpret_cast<char*>(buffer), len, 0);
}

/**
 * @brief Non-blocking poll for incoming PX4 connection.
 *
 * CRITICAL FIX (January 2025): Non-blocking connection accept
 *
 * BEFORE: acceptConnection() used blocking accept() → X-Plane froze
 * AFTER: tryAcceptConnection() polls non-blocking socket → no freeze
 *
 * This function is called every flight loop frame when waiting for connection.
 * Returns immediately if no connection available (EWOULDBLOCK/EAGAIN).
 * Only accepts and initializes when PX4 actually connects.
 */
void ConnectionManager::tryAcceptConnection() {

    if (connected || sockfd == INVALID_SOCKET_HANDLE) {
        return;  // Already connected or no socket
    }

    sockaddr_in cli_addr{};
#if IBM
    int clilen = sizeof(cli_addr);
#else
    socklen_t clilen = sizeof(cli_addr);
#endif

    SocketHandle acceptedSocket = accept(sockfd, (struct sockaddr*)&cli_addr, &clilen);

    if (acceptedSocket == INVALID_SOCKET_HANDLE) {
        // Check if it's "no connection yet" (not an error) or real error
        if (socketWouldBlock()) {
            // No connection pending, not an error - just return and try next frame
            return;
        }

        std::string msg = "px4xplane: Error on accept: " + socketErrorString() + "\n";
        XPLMDebugString(msg.c_str());
        status = "Accept Error";
        setLastMessage("Error accepting PX4 SITL TCP connection.");
        closeSocket(sockfd);
        extern void updateMenuItems();  // Defined in px4xplane.cpp
        updateMenuItems();
        return;
    }

    if (!configureConnectedSocket(acceptedSocket)) {
        closeSocket(acceptedSocket);
        status = "Socket Error";
        setLastMessage("Failed to configure PX4 SITL TCP connection.");
        return;
    }

    newsockfd = acceptedSocket;
    peerEndpoint = endpointString(cli_addr);
    pendingSendQueue.clear();

    // PX4's onboard MAVLink port on the same host, for messages its simulator link ignores.
    // ponytail: PX4 instance 0 only (14280); other instances listen on 14280 + instance.
    closeSocket(onboardUdpSocket);
    onboardUdpSocket = socket(AF_INET, SOCK_DGRAM, 0);
    cli_addr.sin_port = htons(14280);
    if (onboardUdpSocket != INVALID_SOCKET_HANDLE &&
        (!setSocketNonBlocking(onboardUdpSocket, "onboard UDP") ||
         connect(onboardUdpSocket, reinterpret_cast<sockaddr*>(&cli_addr), sizeof(cli_addr)) != 0)) {
        closeSocket(onboardUdpSocket);
    }

    onConnected();
}

void ConnectionManager::onConnected() {
    const char* kind = serialLink ? "PX4 HITL" : "PX4 SITL";
    std::string connectedMsg = std::string("px4xplane: ") + kind + " connected successfully from " + peerEndpoint + "\n";
    XPLMDebugString(connectedMsg.c_str());
    connected = true;

    // UX FIX (January 2025): Update status and notify user
    status = "Connected";
    setLastMessage(std::string(kind) + " connected from " + peerEndpoint);
    XPLMSpeakString("PX4 connected");  // Audio feedback

    // CRITICAL: Update menu to show "Disconnect from SITL"
    extern void updateMenuItems();  // Defined in px4xplane.cpp
    updateMenuItems();

    DataRefManager::enableOverride();

     DataRefManager::initializeMagneticField();
     XPLMDebugString("px4xplane: Init Magnetic Done.\n");

     // Initialize magnetic field with current aircraft position
     GeodeticPosition initialPosition = {
         DataRefManager::getFloat("sim/flightmodel/position/latitude"),
         DataRefManager::getFloat("sim/flightmodel/position/longitude"),
         DataRefManager::getFloat("sim/flightmodel/position/elevation")
     };

     DataRefManager::updateEarthMagneticFieldNED(initialPosition);
     DataRefManager::lastPosition = initialPosition;
     XPLMDebugString("px4xplane: Magnetic field initialized at current position.\n");

     // Load motor mappings from config.ini
     ConfigManager::loadConfiguration();
     extern void initializeMessagePeriods();
     initializeMessagePeriods();
     XPLMDebugString("px4xplane: Motor mappings loaded from config.ini.\n");

     // Debug: Log loaded configuration
     std::string debugMsg = "Config Name: " + ConfigManager::getAirframeDisplayName(ConfigManager::getConfigName()) +
         " (" + ConfigManager::getConfigName() + ")\n";
     XPLMDebugString(debugMsg.c_str());

}


//not working now ... cannot read ini file...
std::map<int, int> ConnectionManager::loadMotorMappings(const std::string& filename) {
    std::map<int, int> motorMappings;
    std::ifstream file(filename);

    if (!file) {
        XPLMDebugString("Error: Unable to open file ");
        XPLMDebugString(filename.c_str());
        XPLMDebugString("\n");
        return motorMappings;
    }

    std::string line;
    while (std::getline(file, line)) {
        // Ignore comments and empty lines
        if (line.empty() || line[0] == '#') continue;

        std::istringstream iss(line);
        std::string key, equals, value;

        if (!(iss >> key >> equals >> value) || equals != "=") {
            XPLMDebugString("Warning: Ignoring malformed line: ");
            XPLMDebugString(line.c_str());
            XPLMDebugString("\n");
            continue;
        }

        // Check if the key is a PX4 motor
        if (key.substr(0, 4) == "PX4_") {
            int px4Motor = std::stoi(key.substr(4));
            int xplaneMotor = std::stoi(value);
            motorMappings[px4Motor] = xplaneMotor;
            XPLMDebugString("Loaded mapping: PX4 motor ");
            XPLMDebugString(std::to_string(px4Motor).c_str());
            XPLMDebugString(" -> X-Plane motor ");
            XPLMDebugString(std::to_string(xplaneMotor).c_str());
            XPLMDebugString("\n");
        }
    }

    if (motorMappings.empty()) {
        XPLMDebugString("Warning: No motor mappings loaded from ");
        XPLMDebugString(filename.c_str());
        XPLMDebugString("\n");
    }

    return motorMappings;
}




void ConnectionManager::disconnect() {
    const bool wasConnected = connected;
    const bool hadSocket =
        (sockfd != INVALID_SOCKET_HANDLE || newsockfd != INVALID_SOCKET_HANDLE);
    if (!wasConnected && !hadSocket) {
        return;
    }

    // CRITICAL FIX (January 2025): Reset state BEFORE closing sockets
    // Order matters:
    //   1. Zero actuator values (prevents ghost commands)
    //   2. Clear MAVLink command history
    //   3. Disable override flags
    //   4. Close sockets

    if (wasConnected) {
        DataRefManager::resetActuatorValues();  // Zero all throttle/control surface datarefs
        MAVLinkManager::reset();                 // Clear actuator command history
        DataRefManager::disableOverride();       // Disable override flags
    }

    closeSocket(sockfd);
    sockfd = INVALID_SOCKET_HANDLE;
#if IBM
    if (serialLink && newsockfd != INVALID_SOCKET_HANDLE) {
        CloseHandle(reinterpret_cast<HANDLE>(newsockfd));  // closesocket() does not close a HANDLE
    } else
#endif
    closeSocket(newsockfd); // Close the newsockfd (close() also closes a POSIX serial fd)
    newsockfd = INVALID_SOCKET_HANDLE;
    closeSocket(onboardUdpSocket);
    serialLink = false;
    pendingSendQueue.clear();
    peerEndpoint.clear();

    connected = false;
    status = "Disconnected";
    setLastMessage(wasConnected ? "Disconnected from PX4." : "PX4 connection wait cancelled.");
    XPLMDebugString(wasConnected ? "px4xplane: Disconnected from PX4\n" : "px4xplane: PX4 connection wait cancelled\n");
    XPLMDebugString("px4xplane: Socket closed\n");

    // UX FIX (January 2025): Update menu and notify user
    if (wasConnected) {
        XPLMSpeakString("Disconnected");  // Audio feedback
    }
    extern void updateMenuItems();  // Defined in px4xplane.cpp
    updateMenuItems();  // Change menu back to "Connect to SITL"
}

void ConnectionManager::closeSocket(SocketHandle& sockfd) {
    if (sockfd != INVALID_SOCKET_HANDLE) {
#if IBM
        closesocket(sockfd);
#elif LIN || APL
        close(sockfd);
#endif
        sockfd = INVALID_SOCKET_HANDLE;
    }



}
uint64_t ConnectionManager::sendData(const uint8_t* buffer, int len) {
    if (!connected || buffer == nullptr || len <= 0) {
        return 0;
    }

    const uint64_t completionToken =
        pendingSendQueue.enqueue(buffer, static_cast<size_t>(len));
    if (completionToken == 0) {
        XPLMDebugString("px4xplane: PX4 transmit queue overflow; disconnecting to preserve MAVLink framing\n");
        setLastMessage("PX4 transmit queue overflow. Connection reset.");
        disconnect();
        return 0;
    }

    return flushSendQueue() ? completionToken : 0;
}

void ConnectionManager::sendOnboardUdp(const uint8_t* buffer, int len) {
    if (serialLink) {
        sendData(buffer, len);  // HITL: the autopilot's own MAVLink receiver is on the serial link
        return;
    }
    if (onboardUdpSocket != INVALID_SOCKET_HANDLE) {
        // Best effort: a lost datagram is replaced by the next one.
        (void)send(onboardUdpSocket, reinterpret_cast<const char*>(buffer), len, 0);
    }
}

bool ConnectionManager::flushSendQueue() {
    constexpr int MAX_SEND_PASSES_PER_FRAME = 16;
    constexpr size_t MAX_SEND_BYTES_PER_FRAME = 64 * 1024;

    if (!connected) {
        return false;
    }

    size_t bytesSentThisCall = 0;
    int passes = 0;
    while (pendingSendQueue.pendingSize() > 0 &&
           passes < MAX_SEND_PASSES_PER_FRAME &&
           bytesSentThisCall < MAX_SEND_BYTES_PER_FRAME) {
        const size_t remaining = pendingSendQueue.pendingSize();
        const size_t requestBytes = std::min(remaining, MAX_SEND_BYTES_PER_FRAME - bytesSentThisCall);
        const int bytesSent = rawSend(pendingSendQueue.data(), static_cast<int>(requestBytes));

        if (bytesSent < 0) {
            if (socketWouldBlock()) {
                return true;
            }

            const std::string error = socketErrorString();
            XPLMDebugString(("px4xplane: Error sending MAVLink data: " + error + "\n").c_str());
            setLastMessage("PX4 MAVLink send failed: " + error);
            disconnect();
            return false;
        }

        if (bytesSent == 0) {
            if (serialLink) {
                return true;  // serial write timeout: UART buffer full, retry next frame
            }
            XPLMDebugString("px4xplane: PX4 closed the MAVLink socket while sending\n");
            disconnect();
            return false;
        }

        pendingSendQueue.consume(static_cast<size_t>(bytesSent));
        bytesSentThisCall += static_cast<size_t>(bytesSent);
        ++passes;
    }

    return connected;
}

bool ConnectionManager::isSendComplete(uint64_t completionToken) {
    return pendingSendQueue.isComplete(completionToken);
}

size_t ConnectionManager::getPendingSendBytes() {
    return pendingSendQueue.pendingSize();
}


void ConnectionManager::receiveData(uint32_t initialWaitUsec) {
    if (!connected) return;

    if (!flushSendQueue()) {
        return;
    }

    constexpr int MAX_RECV_PASSES_PER_FRAME = 16;
    constexpr int RECV_BUFFER_SIZE = 512;
    uint8_t buffer[RECV_BUFFER_SIZE];

    int passes = 0;
    bool pollable = true;
#if IBM
    pollable = !serialLink;  // select() only works on sockets on Windows; the COM port read is non-blocking
#endif
    for (; passes < MAX_RECV_PASSES_PER_FRAME; ++passes) {
      if (pollable) {
        // Set up the read set and timeout for select
        fd_set readSet;
        FD_ZERO(&readSet);
        FD_SET(newsockfd, &readSet);
        struct timeval timeout;
        const uint32_t waitUsec = passes == 0 ? initialWaitUsec : 0;
        timeout.tv_sec = static_cast<long>(waitUsec / 1000000U);
        timeout.tv_usec = static_cast<long>(waitUsec % 1000000U);

        // Use select to check if there is data available to read
#if IBM
        int result = select(0, &readSet, NULL, NULL, &timeout);
#else
        int result = select(newsockfd + 1, &readSet, NULL, NULL, &timeout);
#endif
        if (result < 0) {
            XPLMDebugString("px4xplane: Error in select\n");
            break;
        }
        if (result == 0 || !FD_ISSET(newsockfd, &readSet)) {
            break;
        }
      }

        int bytesReceived = rawRecv(buffer, sizeof(buffer));
        if (bytesReceived < 0) {
            if (socketWouldBlock()) {
                break;
            }
            const std::string error = socketErrorString();
            XPLMDebugString(("px4xplane: Error receiving MAVLink data: " + error + "\n").c_str());
            setLastMessage("PX4 MAVLink receive failed: " + error);
            disconnect();
            return;
        }
        else if (bytesReceived == 0) {
            if (!pollable) {
                break;  // Windows COM port: nothing buffered
            }
            // POSIX: readable but 0 bytes = socket closed or serial hangup (cable pulled)
            XPLMDebugString("px4xplane: PX4 closed the MAVLink link\n");
            disconnect();
            return;
        }
        else if (bytesReceived > 0) {
            setLastMessage("Receiving from PX4!"); // Store the received message
            //XPLMDebugString("px4xplane: Data received: ");
            //XPLMDebugString(reinterpret_cast<char*>(buffer)); // Write the received message to the X-Plane log

            // Call MAVLinkManager::receiveHILActuatorControls() function here
            MAVLinkManager::receiveHILActuatorControls(buffer, bytesReceived);
        }
    }

    if (passes == MAX_RECV_PASSES_PER_FRAME && ConfigManager::debug_verbose_logging) {
        XPLMDebugString("px4xplane: MAVLink receive budget exhausted; remaining data will be processed next frame\n");
    }
}




bool ConnectionManager::isConnected() {
    return connected;
}

/**
 * @brief Check if socket is listening but not yet connected.
 *
 * Returns true when server socket is set up and waiting for PX4 to connect.
 * Used by flight loop to know when to poll for incoming connections.
 *
 * @return true if waiting for connection, false otherwise
 */
bool ConnectionManager::isWaitingForConnection() {
    return (sockfd != INVALID_SOCKET_HANDLE && !connected);
}

bool ConnectionManager::isConnectionActiveOrWaiting() {
    return connected || isWaitingForConnection();
}

const std::string& ConnectionManager::getStatus() {
    return status;
}

const std::string& ConnectionManager::getPeerEndpoint() {
    return peerEndpoint;
}

void ConnectionManager::setLastMessage(const std::string& message) {
    lastMessage = message;
}

const std::string& ConnectionManager::getLastMessage() {
    return lastMessage;
}
#if IBM
void ConnectionManager::cleanupWinSock() {
    WSACleanup();
}
#endif
