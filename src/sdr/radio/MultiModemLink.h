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
/**
 * @file MultiModemLink.h
 * @ingroup modem_fw
 */
#if !defined(__MULTI_MODEM_LINK_H__)
#define __MULTI_MODEM_LINK_H__

#include "Defines.h"

#include <string>
#include <cstdint>

#if !defined(_WIN32)
#include <sys/socket.h>
#include <netinet/in.h>
#endif

namespace radio
{
    // ---------------------------------------------------------------------------
    //  Constants
    // ---------------------------------------------------------------------------

    const uint32_t MULTI_SAMPLES_PER_BLOCK = 720U;
    const uint32_t MULTI_PACKET_SIZE = MULTI_SAMPLES_PER_BLOCK * 3U + 8U;
    const uint32_t MULTI_TX_REPLY_SIZE = MULTI_SAMPLES_PER_BLOCK * 3U + 4U;
    const uint32_t MULTI_RING_DEPTH = MULTI_SAMPLES_PER_BLOCK * 8U;

    // ---------------------------------------------------------------------------
    //  Structure Declaration
    // ---------------------------------------------------------------------------

    /**
     * @brief RX sample frame structure.
     */
    struct RXSampleFrame {
        int16_t  sample;    ///< I/Q sample value.
        uint8_t  control;   ///< Per-sample control mark.
        uint16_t rssi;      ///< Received signal strength indication.
    };

    // ---------------------------------------------------------------------------
    //  Structure Declaration
    // ---------------------------------------------------------------------------

    /**
     * @brief TX sample frame structure.
     */
    struct TXSampleFrame {
        int16_t sample;     ///< I/Q sample value.
        uint8_t control;    ///< Per-sample control mark.
    };

    // ---------------------------------------------------------------------------
    //  Class Declaration
    // ---------------------------------------------------------------------------

    /**
     * @brief Per-modem UDP link to MMDVM-Multi, implementing the MMDVM-IQ SDRMulti wire protocol.
     * @ingroup modem_fw
     */
    class DSP_FW_API MultiModemLink {
    public:
        /**
         * @brief Initializes a new instance of the MultiModemLink class.
         */
        MultiModemLink(bool debug);
        /**
         * @brief Finalizes an instance of the MultiModemLink class.
         */
        ~MultiModemLink();

        /**
         * @brief Configures the UDP endpoints before calling open().
         * @param localAddr Local bind address for the socket.
         * @param localPort Local bind port for the socket.
         * @param multiAddr MMDVM-Multi peer address.
         * @param multiPort MMDVM-Multi peer port.
         */
        void setAddress(const std::string& localAddr, uint16_t localPort, const std::string& multiAddr, uint16_t multiPort);

        /**
         * @brief Binds the local UDP socket and resolves the MMDVM-Multi peer address.
         * @returns bool True if the socket was opened successfully; false otherwise.
         */
        bool open();
        /**
         * @brief Closes the UDP socket.
         */
        void close();

        /**
         * @brief Drives one UDP exchange cycle with MMDVM-Multi (mirrors CSDRMulti::process).
         * Polls for an incoming RX datagram, sends TX reply, and enqueues RX samples to the ring.
         * Call this from the modem clock thread each tick.
         */
        void process();

        /**
         * @brief Dequeues exactly count RX samples from the ring buffer.
         * @param samples Output buffer for sample values.
         * @param control Output buffer for per-sample control marks.
         * @param rssi Output buffer for per-sample RSSI values.
         * @param count Number of samples to dequeue.
         * @returns int Count on success; 0 if not enough data available.
         */
        int readRx(int16_t* samples, uint8_t* control, uint16_t* rssi, int count);

        /**
         * @brief Enqueues one already-scaled TX sample to the ring buffer.
         * @param sample I/Q sample value.
         * @param control Per-sample control mark.
         */
        void enqueueTx(int16_t sample, uint8_t control);

        /**
         * @brief Gets the count of samples in the RX ring buffer.
         * @returns uint32_t Number of enqueued RX samples.
         */
        uint32_t rxCount() const;
        /**
         * @brief Gets the count of samples in the TX ring buffer.
         * @returns uint32_t Number of enqueued TX samples.
         */
        uint32_t txCount() const;
        /**
         * @brief Clears all queued TX samples.
         * @returns uint32_t Number of dropped queued TX samples.
         */
        uint32_t clearTx();
        /**
         * @brief Gets the remaining space in the TX ring buffer.
         * @returns uint16_t Number of free sample slots.
         */
        uint16_t getTxSpace() const;
        /**
         * @brief Checks and clears the RX overflow flag.
         * @returns bool True if an RX overflow occurred; false otherwise.
         */
        bool hasRxOverflowed();

    private:
        int m_fd;
        struct sockaddr_storage m_modemAddr;
        socklen_t m_modemAddrLen;

        bool m_debug;

        std::string m_localAddr;
        uint16_t m_localPort;
        std::string m_multiAddr;
        uint16_t m_multiPort;

        // Lock-free ring buffers (single-thread access from modem clock thread)
        RXSampleFrame m_rxRing[MULTI_RING_DEPTH];
        uint32_t m_rxHead;
        uint32_t m_rxTail;

        TXSampleFrame m_txRing[MULTI_RING_DEPTH];
        uint32_t m_txHead;
        uint32_t m_txTail;

        bool m_rxOverflow;
        uint32_t m_noPollWarnCtr;
    };
} // namespace radio

#endif // __MULTI_MODEM_LINK_H__
