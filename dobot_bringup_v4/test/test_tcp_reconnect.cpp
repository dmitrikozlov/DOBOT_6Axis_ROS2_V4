/**
 * Regression tests for recovery of the controller TCP links.
 *
 * Restarting the Dobot controller used to require restarting the ROS node: the
 * links never came back on their own. Three separate defects caused that, one
 * per test below. Each test drives a throwaway loopback listener — no robot and
 * no ROS graph required.
 */

#include <gtest/gtest.h>
#include <dobot_bringup/command.h>
#include <dobot_bringup/tcp_socket.h>
#include <dirent.h>
#include <atomic>
#include <thread>

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// A loopback listener standing in for the controller. Binds an ephemeral port
// unless a specific one is requested (so a test can re-listen on a port it has
// deliberately vacated).
class Listener
{
public:
    explicit Listener(uint16_t port = 0)
    {
        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        int one = 1;
        ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(port);
        bound_ = fd_ >= 0 && ::bind(fd_, (sockaddr *)&addr, sizeof(addr)) == 0 &&
                 ::listen(fd_, 4) == 0;
        if (!bound_)
            return;

        socklen_t len = sizeof(addr);
        ::getsockname(fd_, (sockaddr *)&addr, &len);
        port_ = ntohs(addr.sin_port);
    }

    ~Listener()
    {
        if (fd_ >= 0)
            ::close(fd_);
    }

    bool bound() const { return bound_; }
    uint16_t port() const { return port_; }

    // Accept a pending connection, waiting up to timeout_ms. -1 if none arrived.
    int accept(int timeout_ms)
    {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd_, &fds);
        timeval tv{ timeout_ms / 1000, (timeout_ms % 1000) * 1000 };
        if (::select(fd_ + 1, &fds, nullptr, nullptr, &tv) <= 0)
            return -1;
        return ::accept(fd_, nullptr, nullptr);
    }

private:
    int fd_ = -1;
    bool bound_ = false;
    uint16_t port_ = 0;
};

// Number of descriptors this process holds open, or -1 where /proc is absent.
static int openFdCount()
{
    DIR *dir = ::opendir("/proc/self/fd");
    if (dir == nullptr)
        return -1;
    int count = 0;
    while (::readdir(dir) != nullptr)
        count++;
    ::closedir(dir);
    return count;
}

// A port with nothing listening on it: bind one, then let it go.
static uint16_t vacantPort()
{
    Listener probe;
    return probe.bound() ? probe.port() : 0;
}

// ---------------------------------------------------------------------------
// TcpClient
// ---------------------------------------------------------------------------

// A failed ::connect() leaves the socket spent — retrying on the same fd fails
// forever with EINVAL. connect() must therefore start from a fresh socket every
// time, or the very first attempt made while the controller was still booting
// would wedge the reconnect loop for the life of the process.
TEST(TcpClientReconnect, ConnectSucceedsAfterAFailedAttempt)
{
    uint16_t port = vacantPort();
    ASSERT_NE(port, 0);

    TcpClient client("127.0.0.1", port);
    EXPECT_THROW(client.connect(), TcpClientException);
    EXPECT_FALSE(client.isConnect());

    Listener server(port);
    ASSERT_TRUE(server.bound());

    ASSERT_NO_THROW(client.connect());
    EXPECT_TRUE(client.isConnect());
    int peer = server.accept(1000);
    EXPECT_GE(peer, 0);
    if (peer >= 0)
        ::close(peer);
}

// disConnect() used to clear fd_ before closing it, so it closed -1 and leaked
// the real descriptor — once reconnect attempts became frequent that would
// exhaust the process's descriptors.
TEST(TcpClientReconnect, DisconnectClosesTheDescriptor)
{
    int before = openFdCount();
    if (before < 0)
        GTEST_SKIP() << "/proc/self/fd unavailable on this platform";

    Listener server;
    ASSERT_TRUE(server.bound());
    TcpClient client("127.0.0.1", server.port());

    for (int i = 0; i < 20; i++)
    {
        ASSERT_NO_THROW(client.connect());
        int peer = server.accept(1000);
        ASSERT_GE(peer, 0);
        ::close(peer);
        client.disConnect();
    }

    EXPECT_LE(openFdCount(), before + 1);  // +1 for the listener itself
}

// A recv timeout says nothing about the socket, so it must not tear it down on
// its own — but the link has to stay droppable and re-establishable, which is
// how recvTask recovers from a silent controller.
TEST(TcpClientReconnect, TimeoutKeepsLinkThenReconnects)
{
    Listener server;
    ASSERT_TRUE(server.bound());
    TcpClient client("127.0.0.1", server.port());

    ASSERT_NO_THROW(client.connect());
    int peer = server.accept(1000);
    ASSERT_GE(peer, 0);

    uint8_t buf[64];
    EXPECT_FALSE(client.tcpRecvExact(buf, sizeof(buf), 50));  // server sends nothing
    EXPECT_TRUE(client.isConnect());

    client.disConnect();
    EXPECT_FALSE(client.isConnect());
    ::close(peer);

    ASSERT_NO_THROW(client.connect());
    EXPECT_TRUE(client.isConnect());
    int peer2 = server.accept(1000);
    EXPECT_GE(peer2, 0);
    if (peer2 >= 0)
        ::close(peer2);
}

// ---------------------------------------------------------------------------
// CRCommanderRos2::recvTask
// ---------------------------------------------------------------------------

// The reported failure: a controller restart leaves the realtime socket
// half-open (the controller never gets to send a FIN), so recv only ever times
// out while the connection still looks up. recvTask must drop the link and
// reconnect — observed here as a second connection arriving on the realtime
// port after the fake controller goes quiet.
TEST(CommanderReconnect, SilentRealtimeLinkIsDroppedAndReconnected)
{
    Listener realtime(30004);
    Listener dashboard(29999);
    if (!realtime.bound() || !dashboard.bound())
        GTEST_SKIP() << "ports 30004/29999 busy (a robot or another test run?)";

    CRCommanderRos2 commander("127.0.0.1");
    commander.init();

    int first = realtime.accept(2000);
    ASSERT_GE(first, 0) << "commander never opened the realtime link";
    int dash = dashboard.accept(2000);
    EXPECT_GE(dash, 0);

    // Send nothing on the accepted realtime socket: three 1 s recv timeouts must
    // convince recvTask the link is dead, and it must then reconnect.
    int second = realtime.accept(8000);
    EXPECT_GE(second, 0) << "commander never reconnected the realtime link";

    if (second >= 0)
        ::close(second);
    ::close(first);
    if (dash >= 0)
        ::close(dash);
}

// The field failure this guards: the realtime stream desynchronises (a
// mid-packet stall used to make tcpRecvExact discard the bytes it had already
// consumed), after which every read succeeds but lands mid-packet. The old code
// published that garbage — robot_mode read 0, q_actual read zeros, and the FJT
// executor refused every trajectory until the node was restarted by hand.
// recvTask must instead notice the framing markers are wrong and drop the link.
TEST(CommanderReconnect, MisframedRealtimePacketIsRejectedAndLinkDropped)
{
    Listener realtime(30004);
    Listener dashboard(29999);
    if (!realtime.bound() || !dashboard.bound())
        GTEST_SKIP() << "ports 30004/29999 busy (a robot or another test run?)";

    CRCommanderRos2 commander("127.0.0.1");
    commander.init();

    int first = realtime.accept(2000);
    ASSERT_GE(first, 0) << "commander never opened the realtime link";
    int dash = dashboard.accept(2000);

    // A well-framed packet first, so we know the good path still stores data.
    RealTimeData good{};
    good.len = sizeof(RealTimeData);
    good.test_value = 0x0123456789ABCDEFULL;
    good.robot_mode = 5;
    ASSERT_EQ(::write(first, &good, sizeof(good)), (ssize_t)sizeof(good));

    for (int i = 0; i < 200 && commander.getRealData().robot_mode != 5; i++)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_EQ(commander.getRealData().robot_mode, 5u) << "valid packet was not stored";
    EXPECT_GE(commander.realtimeAgeMs(), 0) << "valid packet did not stamp the clock";

    // Now a packet-sized block that is NOT on a packet boundary: correct size,
    // wrong markers. It must be rejected, and the link dropped so the reconnect
    // resynchronises — observed as a second connection on the realtime port.
    RealTimeData bad{};
    bad.len = 0;
    bad.test_value = 0xDEADBEEFDEADBEEFULL;
    bad.robot_mode = 0;
    ASSERT_EQ(::write(first, &bad, sizeof(bad)), (ssize_t)sizeof(bad));

    int second = realtime.accept(8000);
    EXPECT_GE(second, 0) << "commander kept a desynchronised link open";
    EXPECT_EQ(commander.getRealData().robot_mode, 5u)
        << "out-of-frame packet overwrote the last good one";

    if (second >= 0)
        ::close(second);
    ::close(first);
    if (dash >= 0)
        ::close(dash);
}

// A permanently misframed realtime stream must not become a reconnect storm.
//
// The out-of-frame branch drops the link and the loop immediately reconnects.
// The controller pushes a packet every ~8 ms, so with nothing to rate-limit it
// that is ~100 TCP connects/sec against port 30004 — and it is SILENT, because
// the error is edge-triggered on `realtime_healthy`, which never resets without
// a good packet. The only visible symptom is CPU.
TEST(CommanderReconnect, MisframedRealtimeBacksOffInsteadOfStorming)
{
    Listener realtime(30004);
    Listener dashboard(29999);
    if (!realtime.bound() || !dashboard.bound())
        GTEST_SKIP() << "ports 30004/29999 busy (a robot or another test run?)";

    CRCommanderRos2 commander("127.0.0.1");
    commander.init();

    int dash = dashboard.accept(2000);

    RealTimeData bad{};
    bad.len = 0;
    bad.test_value = 0xDEADBEEFDEADBEEFULL;

    // Meet every reconnect with another out-of-frame packet for a fixed window,
    // and count how many times the commander comes back.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    int reconnects = 0;
    while (std::chrono::steady_clock::now() < deadline)
    {
        int sock = realtime.accept(200);
        if (sock < 0)
            continue;
        ++reconnects;
        (void)::write(sock, &bad, sizeof(bad));
        ::close(sock);
    }

    // One per backoff period over a 3 s window, plus the initial connect and
    // scheduling slop. Without the backoff this runs into the hundreds.
    EXPECT_LE(reconnects, 6)
        << "realtime link reconnected " << reconnects << " times in 3 s — a "
           "misframed stream is storming the controller instead of backing off";

    if (dash >= 0)
        ::close(dash);
}

// A controller reboot leaves the dashboard socket half-open, and nothing shows
// it until the first command is refused with a reset. When the uptime in the
// feed goes back, recvTask must reconnect the dashboard before any command.
TEST(CommanderReconnect, ControllerRebootReconnectsTheDashboard)
{
    Listener realtime(30004);
    Listener dashboard(29999);
    if (!realtime.bound() || !dashboard.bound())
        GTEST_SKIP() << "ports 30004/29999 busy (a robot or another test run?)";

    CRCommanderRos2 commander("127.0.0.1");
    commander.init();
    int dash = dashboard.accept(2000);
    ASSERT_GE(dash, 0) << "commander never opened the dashboard link";

    // Serve one packet on a fresh realtime connection, then drop it.
    auto serve = [&](uint64_t run_time) {
        int sock = realtime.accept(5000);
        ASSERT_GE(sock, 0) << "commander never (re)opened the realtime link";
        RealTimeData packet{};
        packet.len = sizeof(RealTimeData);
        packet.test_value = 0x0123456789ABCDEFULL;
        packet.robot_mode = run_time;
        packet.run_time = run_time;
        ASSERT_EQ(::write(sock, &packet, sizeof(packet)), (ssize_t)sizeof(packet));
        for (int i = 0; i < 200 && commander.getRealData().robot_mode != run_time; i++)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        ASSERT_EQ(commander.getRealData().run_time, run_time);
        ::close(sock);
    };

    serve(100);
    serve(101);  // a dropped link, same boot
    int same_boot = dashboard.accept(500);
    EXPECT_LT(same_boot, 0) << "dashboard reconnected without a reboot";
    if (same_boot >= 0)
        ::close(same_boot);

    serve(5);  // uptime went back: rebooted
    int new_boot = dashboard.accept(3000);
    EXPECT_GE(new_boot, 0) << "dashboard kept its socket from the previous boot";
    if (new_boot >= 0)
        ::close(new_boot);
    ::close(dash);
}

// A mid-packet stall must be reported as a hard framing failure, not as a
// benign timeout: the bytes already consumed are gone, so the caller has to
// drop the link rather than resume reading in the middle of a packet.
TEST(TcpRecvExact, MidPacketTimeoutThrowsInsteadOfDiscardingBytes)
{
    Listener server;
    ASSERT_TRUE(server.bound());

    TcpClient client("127.0.0.1", server.port());
    ASSERT_NO_THROW(client.connect());
    int peer = server.accept(1000);
    ASSERT_GE(peer, 0);

    // Half a "packet", then silence.
    uint8_t half[64] = {};
    ASSERT_EQ(::write(peer, half, sizeof(half)), (ssize_t)sizeof(half));

    uint8_t buf[128];
    EXPECT_THROW(client.tcpRecvExact(buf, sizeof(buf), 200), TcpClientException);
    EXPECT_FALSE(client.isConnect());

    ::close(peer);
}

// An idle link with nothing consumed is still a plain timeout — the caller
// counts those and only gives up after several in a row.
TEST(TcpRecvExact, IdleLinkReturnsFalseAndStaysConnected)
{
    Listener server;
    ASSERT_TRUE(server.bound());

    TcpClient client("127.0.0.1", server.port());
    ASSERT_NO_THROW(client.connect());
    int peer = server.accept(1000);
    ASSERT_GE(peer, 0);

    uint8_t buf[128];
    EXPECT_FALSE(client.tcpRecvExact(buf, sizeof(buf), 200));
    EXPECT_TRUE(client.isConnect());

    ::close(peer);
}

// ---------------------------------------------------------------------------
// Packet time
// ---------------------------------------------------------------------------

// Joint states are stamped with the packet's time: a packet that sat in the
// socket is as old as the controller's clock says, not as old as its arrival.
TEST(CommanderPacketTime, AQueuedPacketKeepsItsControllerTime)
{
    Listener realtime(30004);
    Listener dashboard(29999);
    if (!realtime.bound() || !dashboard.bound())
        GTEST_SKIP() << "ports 30004/29999 busy (a robot or another test run?)";

    CRCommanderRos2 commander("127.0.0.1");
    commander.init();
    int sock = realtime.accept(2000);
    ASSERT_GE(sock, 0) << "commander never opened the realtime link";
    int dash = dashboard.accept(2000);

    auto send = [&](uint64_t mode) {
        RealTimeData packet{};
        packet.len = sizeof(RealTimeData);
        packet.test_value = 0x0123456789ABCDEFULL;
        packet.robot_mode = mode;
        packet.controller_timer = 1000;
        ASSERT_EQ(::write(sock, &packet, sizeof(packet)), (ssize_t)sizeof(packet));
        for (int i = 0; i < 200 && commander.getRealData().robot_mode != mode; i++)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        ASSERT_EQ(commander.getRealData().robot_mode, mode);
    };
    double joints[6];
    std::chrono::steady_clock::time_point first, second;

    send(5);
    ASSERT_TRUE(commander.getCurrentJointStatus(joints, &first));
    EXPECT_LT(std::chrono::steady_clock::now() - first, std::chrono::milliseconds(50));

    // The same controller time 150 ms later: a packet that waited 150 ms
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    send(6);
    ASSERT_TRUE(commander.getCurrentJointStatus(joints, &second));
    EXPECT_LT(std::chrono::abs(second - first), std::chrono::milliseconds(1));

    ::close(sock);
    if (dash >= 0)
        ::close(dash);
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
