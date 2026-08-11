// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - MMDVM-IQ SDR Bridge
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 *  Copyright (C) 2026 Bryan Biedenkapp, N2PLL
 *
 * Based on MMDVM-IQ CSDRMulti:
 *  Copyright (C) 2025,2026 by Jonathan Naylor G4KLX
 *  Copyright (C) 2026 by Adrian Musceac YO8RZZ
 *  Copyright (C) 2026 by Shawn Chain BG5HHP
 */
#include "radio/MultiModemLink.h"
#include "common/Log.h"
#include "common/Utils.h"

#include <cstring>
#include <cerrno>
#include <string>
#include <unistd.h>
#include <sys/types.h>
#include <netdb.h>
#include <arpa/inet.h>
#include <sys/select.h>

using namespace radio;

// ---------------------------------------------------------------------------
//  Public Class Members
// ---------------------------------------------------------------------------

/* Initializes a new instance of the MultiModemLink class. */

MultiModemLink::MultiModemLink(bool debug) :
    m_fd(-1),
    m_modemAddr(),
    m_modemAddrLen(0U),
    m_debug(debug),
    m_localAddr("127.0.0.1"),
    m_localPort(48100U),
    m_multiAddr("127.0.0.1"),
    m_multiPort(48200U),
    m_rxHead(0U), m_rxTail(0U),
    m_txHead(0U), m_txTail(0U),
    m_rxOverflow(false),
    m_noPollWarnCtr(0U)
{
    ::memset(m_rxRing, 0, sizeof(m_rxRing));
    ::memset(m_txRing, 0, sizeof(m_txRing));
    ::memset(&m_modemAddr, 0, sizeof(m_modemAddr));
}

/* Finalizes an instance of the MultiModemLink class. */

MultiModemLink::~MultiModemLink()
{
    close();
}

/* Configures the UDP endpoints before calling open(). */

void MultiModemLink::setAddress(const std::string& localAddr, uint16_t localPort, const std::string& multiAddr, uint16_t multiPort)
{
    m_localAddr = localAddr;
    m_localPort = localPort;
    m_multiAddr = multiAddr;
    m_multiPort = multiPort;
}

/* Binds the local UDP socket and resolves the MMDVM-Multi peer address. */

bool MultiModemLink::open()
{
    if (m_fd >= 0)
        return true;

    struct addrinfo hints, *res;
    ::memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    hints.ai_flags = AI_NUMERICSERV;

    // resolve the local address for binding
    std::string localPortStr = std::to_string(m_localPort);
    int err = ::getaddrinfo(m_localAddr.empty() ? nullptr : m_localAddr.c_str(), localPortStr.c_str(), &hints, &res);
    if (err != 0) {
        ::LogError(LOG_SDR, "MultiModemLink, getaddrinfo bind, error = %s", ::gai_strerror(err));
        return false;
    }

    // create the UDP socket
    m_fd = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (m_fd < 0) {
        ::LogError(LOG_SDR, "MultiModemLink, socket(), error = %s", ::strerror(errno));
        ::freeaddrinfo(res);
        return false;
    }

    int opt = 1;
    ::setsockopt(m_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    // bind the local address to the socket
    if (::bind(m_fd, res->ai_addr, res->ai_addrlen) < 0) {
        ::LogError(LOG_SDR, "MultiModemLink, bind() %s:%u: %s", m_localAddr.c_str(), m_localPort, ::strerror(errno));
        ::freeaddrinfo(res);
        ::close(m_fd);
        m_fd = -1;
        return false;
    }
    ::freeaddrinfo(res);

    ::memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    hints.ai_flags = AI_NUMERICSERV;

    // resolve the MMDVM-Multi peer address for sending datagrams
    std::string multiPortStr = std::to_string(m_multiPort);
    err = ::getaddrinfo(m_multiAddr.c_str(), multiPortStr.c_str(), &hints, &res);
    if (err != 0) {
        ::LogError(LOG_SDR, "MultiModemLink, getaddrinfo multi, error = %s", ::gai_strerror(err));
        ::close(m_fd);
        m_fd = -1;
        return false;
    }

    ::memcpy(&m_modemAddr, res->ai_addr, res->ai_addrlen);
    m_modemAddrLen = (socklen_t)res->ai_addrlen;
    ::freeaddrinfo(res);

    ::LogInfoEx(LOG_SDR, "MultiModemLink, socket local(%s:%u) <--> multi(%s:%u)", m_localAddr.c_str(), m_localPort, m_multiAddr.c_str(), m_multiPort);
    return true;
}

/* Closes the UDP socket. */

void MultiModemLink::close()
{
    if (m_fd >= 0) {
        ::close(m_fd);
        m_fd = -1;
    }
}

/* Drives one UDP exchange cycle with MMDVM-Multi, sending TX reply and receiving RX samples. */

void MultiModemLink::process()
{
    if (m_fd < 0)
        return;

    // non-blocking poll for an incoming request datagram
    struct timeval tv = {0, 0};
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(m_fd, &rfds);
    const int sel = ::select(m_fd + 1, &rfds, nullptr, nullptr, &tv);
    if (sel == 0) {
        if (m_debug && txCount() >= MULTI_SAMPLES_PER_BLOCK) {
            m_noPollWarnCtr++;
            if ((m_noPollWarnCtr % 1000U) == 0U) {
                ::LogDebugEx(LOG_SDR, "MultiModemLink::process()",
                    "TX queued (%u samples) but no MMDVM-Multi poll datagram yet", txCount());
            }
        }
        return;
    }

    m_noPollWarnCtr = 0U;
    if (sel < 0) {
        ::LogError(LOG_SDR, "MultiModemLink, select() failed: %s", ::strerror(errno));
        return;
    }

    // receive the incoming request datagram
    uint8_t recvBuf[MULTI_PACKET_SIZE];
    ssize_t bytes = ::recvfrom(m_fd, recvBuf, MULTI_PACKET_SIZE, 0, nullptr, nullptr);
    if (bytes < 0) {
        ::LogError(LOG_SDR, "MultiModemLink, recvfrom() failed: %s", ::strerror(errno));
        return;
    }

    if (bytes != (ssize_t)MULTI_PACKET_SIZE) {
        if (bytes > 0)
            ::LogError(LOG_SDR, "MultiModemLink, short recieve %zd (expected %u)", bytes, MULTI_PACKET_SIZE);
        return;
    }

    // reply with TX samples first (mirrors MMDVM-IQ ordering: reply before consuming RX)
    if (txCount() >= MULTI_SAMPLES_PER_BLOCK) {
        uint8_t reply[MULTI_TX_REPLY_SIZE];
        ::memset(reply, 0, MULTI_TX_REPLY_SIZE);

        uint32_t cnt = MULTI_SAMPLES_PER_BLOCK;
        ::memcpy(reply, &cnt, sizeof(uint32_t));

        if (m_debug)
            Utils::dump(1U, "MultiModemLink, TX reply", reply, MULTI_TX_REPLY_SIZE);

        // copy TX samples from the ring buffer into the reply packet
        for (uint32_t i = 0U; i < MULTI_SAMPLES_PER_BLOCK; i++) {
            const TXSampleFrame& f = m_txRing[m_txTail % MULTI_RING_DEPTH];
            m_txTail++;

            ::memcpy(reply + sizeof(uint32_t) + i, &f.control, sizeof(uint8_t));
            ::memcpy(reply + sizeof(uint32_t) + MULTI_SAMPLES_PER_BLOCK + i * sizeof(int16_t), &f.sample, sizeof(int16_t));
        }

        // send the reply packet containing TX samples to the modem
        const ssize_t sent = ::sendto(m_fd, reply, MULTI_TX_REPLY_SIZE, 0, (struct sockaddr*)&m_modemAddr, m_modemAddrLen);
        if (sent < 0)
            ::LogError(LOG_SDR, "MultiModemLink, sendto(TX reply) failed: %s", ::strerror(errno));
    } else {
        // no TX data available; send 4-byte empty reply
        uint32_t zero = 0U;
        const ssize_t sent = ::sendto(m_fd, &zero, sizeof(zero), 0, (struct sockaddr*)&m_modemAddr, m_modemAddrLen);
        if (sent < 0)
            ::LogError(LOG_SDR, "MultiModemLink, sendto(empty reply) failed: %s", ::strerror(errno));
    }

    // parse the RX payload from MMDVM-Multi
    uint32_t dataSize = 0U;
    ::memcpy(&dataSize, recvBuf, sizeof(uint32_t));
    if (dataSize != MULTI_SAMPLES_PER_BLOCK) {
        ::LogError(LOG_SDR, "MultiModemLink, malformed RX packet, dataSize = %u", dataSize);
        return;
    }

    if (m_debug)
        Utils::dump(1U, "MultiModemLink, RX payload", recvBuf, dataSize);

    uint32_t rssi = 0U;
    ::memcpy(&rssi, recvBuf + sizeof(uint32_t), sizeof(uint32_t));

    // copy RX samples from the received packet into the ring buffer
    for (uint32_t i = 0U; i < dataSize; i++) {
        if (rxCount() >= MULTI_RING_DEPTH) {
            m_rxOverflow = true;
            break;
        }

        RXSampleFrame frame;
        ::memcpy(&frame.control, recvBuf + 2U * sizeof(uint32_t) + i, sizeof(uint8_t));
        ::memcpy(&frame.sample, recvBuf + 2U * sizeof(uint32_t) + dataSize * sizeof(uint8_t) + i * sizeof(int16_t), sizeof(int16_t));
        frame.rssi = (uint16_t)rssi;

        m_rxRing[m_rxHead % MULTI_RING_DEPTH] = frame;
        m_rxHead++;
    }
}

/* Dequeues exactly count RX samples from the ring; returns count on success, 0 if insufficient data. */

int MultiModemLink::readRx(int16_t* samples, uint8_t* control, uint16_t* rssi, int count)
{
    if ((int)rxCount() < count)
        return 0;

    // dequeue RX samples from the ring buffer into the provided arrays
    for (int i = 0; i < count; i++) {
        const RXSampleFrame& f = m_rxRing[m_rxTail % MULTI_RING_DEPTH];
        m_rxTail++;

        samples[i] = f.sample;
        control[i] = f.control;
        rssi[i] = f.rssi;
    }

    return count;
}

/* Enqueues one already-scaled TX sample; does nothing if ring is full. */

void MultiModemLink::enqueueTx(int16_t sample, uint8_t control)
{
    if (txCount() >= MULTI_RING_DEPTH)
        return;

    m_txRing[m_txHead % MULTI_RING_DEPTH] = {sample, control};
    m_txHead++;
}

/* Returns the count of enqueued RX samples in the ring. */

uint32_t MultiModemLink::rxCount() const 
{ 
    return m_rxHead - m_rxTail; 
}

/* Returns the count of enqueued TX samples in the ring. */

uint32_t MultiModemLink::txCount() const 
{
    return m_txHead - m_txTail;
}

/* Clears all queued TX samples and returns the number dropped. */

uint32_t MultiModemLink::clearTx()
{
    const uint32_t dropped = txCount();
    m_txTail = m_txHead;
    return dropped;
}

/* Returns the remaining free space in the TX ring buffer. */

uint16_t MultiModemLink::getTxSpace() const
{
    uint32_t used = txCount();
    return (uint16_t)(used < MULTI_RING_DEPTH ? MULTI_RING_DEPTH - used : 0U);
}

/* Checks and clears the RX overflow flag. */

bool MultiModemLink::hasRxOverflowed()
{
    bool v = m_rxOverflow;
    m_rxOverflow = false;
    return v;
}
