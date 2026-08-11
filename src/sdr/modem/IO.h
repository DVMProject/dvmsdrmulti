// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - MMDVM-IQ SDR Bridge
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 *  Copyright (C) 2015,2016,2017 Jonathan Naylor, G4KLX
 *  Copyright (C) 2017-2026 Bryan Biedenkapp, N2PLL
 *
 */
/**
 * @file IO.h
 * @ingroup modem_fw
 */
#if !defined(__IO_H__)
#define __IO_H__

#include "Defines.h"
#include "modem/SerialPort.h"
#include "SampleBuffer.h"
#include "radio/MultiModemLink.h"

#include <cstdint>
#include <string>

namespace modem
{
    // ---------------------------------------------------------------------------
    //  Class Declaration
    // ---------------------------------------------------------------------------

    /**
     * @brief Implements the input/output data path with the radio air interface.
     * @ingroup modem_fw
     */
    class DSP_FW_API IO {
    public:
        /**
         * @brief Initializes a new instance of the IO class.
         */
        IO(modem::Modem* modem, bool debug);
        /**
         * @brief Finalizes a new instance of the IO class.
         */
        ~IO();

        /**
         * @brief Starts air interface sampler.
         */
        void start();

        /**
         * @brief Process samples from air interface.
         */
        void process();

        /**
         * @brief Write samples to air interface.
         * @param mode 
         * @param samples Samples to write.
         * @param length Length of samples buffer.
         * @param control 
         */
        void write(DVM_STATE mode, q15_t* samples, uint16_t length, const uint8_t* control = NULL);

        /**
         * @brief Helper to get how much space the transmit ring buffer has for samples.
         * @returns uint16_t Amount of space in the transmit ring buffer for samples.
         */
        uint16_t getSpace() const;
        /**
         * @brief 
         * @param dcd 
         */
        void setDecode(bool dcd);
        /**
         * @brief 
         * @param detect 
         */
        void setADCDetection(bool detect);
        /**
         * @brief Helper to set the modem air interface state.
         */
        void setMode();
        /**
         * @brief Helper to assert or deassert radio PTT.
         */
        void setTransmit();

        /**
         * @brief Sets various air interface parameters.
         * @param rxInvert Flag indicating the Rx polarity should be inverted.
         * @param txInvert Flag indicating the Tx polarity should be inverted.
         * @param pttInvert Flag indicating the PTT polarity should be inverted.
         * @param rxLevel Rx Level.
         * @param cwIdTXLevel CWID Transmit Level.
         * @param dmrTXLevel DMR Transmit Level.
         * @param p25TXLevel P25 Transmit Level.
         * @param nxdnTXLevel NXDN Transmit Level.
         */
        void setParameters(bool rxInvert, bool txInvert, bool pttInvert, uint8_t rxLevel,
                           uint8_t cwIdTXLevel, uint8_t dmrTXLevel, uint8_t p25TXLevel, uint8_t nxdnTXLevel);
        /**
         * @brief Sets the software Rx sample level.
         * @param rxLevel Rx Level.
         */
        void setRXLevel(uint8_t rxLevel);

        /**
         * @brief Sets the per-modem UDP endpoints for MMDVM-Multi.
         * @param localAddr Local bind address.
         * @param localPort Local bind port.
         * @param multiAddr MMDVM-Multi peer address.
         * @param multiPort MMDVM-Multi peer port.
         */
        void setMultiAddress(const std::string& localAddr, uint16_t localPort, const std::string& multiAddr, uint16_t multiPort);

        /**
         * @brief Helper to get the state of the ADC and DAC overflow flags.
         * @param[out] adcOverflow 
         * @param[out] dacOverflow 
         */
        void getOverflow(bool& adcOverflow, bool& dacOverflow);
        /**
         * @brief Flag indicating the TX ring buffer has overflowed.
         * @returns bool Flag indicating the TX ring buffer has overflowed.
         */
        bool hasTXOverflow();
        /**
         * @brief Flag indicating the RX ring buffer has overflowed.
         * @returns bool Flag indicating the RX ring buffer has overflowed.
         */
        bool hasRXOverflow();
        /**
         * @brief Flag indicating the air interface is locked out from transmitting.
         * @returns bool Flag indicating the air interface is locked out from transmitting.
         */
        bool hasLockout() const;
        /**
         * @brief 
         */
        void resetWatchdog();
        /**
         * @brief 
         * @returns uint32_t 
         */
        uint32_t getWatchdog();
        /**
         * @brief Gets the CPU type the firmware is running on.
         * @returns uint8_t 
         */
        uint8_t getCPU() const;
        /**
         * @brief Gets the unique identifier for the air interface.
         * @param buffer 
         */
        void getUDID(uint8_t* buffer);
        /**
         * @brief 
         */
        void resetMCU();

    private:
        friend class modem::Modem;
        modem::Modem* m_modem;

        bool m_started;

        SampleBuffer m_txBuffer;
        radio::MultiModemLink m_link;

        arm_fir_instance_q15 m_rrc_0_2_Filter;
        arm_fir_instance_q15 m_boxcar_5_Filter;
        arm_biquad_casd_df1_inst_q31 m_dcFilter;

        q15_t m_rrc_0_2_State[70U];      // NoTaps + BlockSize - 1, 42 + 20 - 1 plus some spare
        q15_t m_boxcar_5_State[30U];     // NoTaps + BlockSize - 1, 6 + 20 - 1 plus some spare

    #if NXDN_BOXCAR_FILTER
        arm_fir_instance_q15 m_boxcar_10_Filter;
        q15_t m_boxcar_10_State[40U];   // NoTaps + BlockSize - 1, 10 + 20 - 1 plus some spare
    #else
        arm_fir_instance_q15 m_nxdn_0_2_Filter;
        arm_fir_instance_q15 m_nxdn_ISinc_Filter;
        q15_t m_nxdn_0_2_State[110U];   // NoTaps + BlockSize - 1, 82 + 20 - 1 plus some spare
        q15_t m_nxdn_ISinc_State[60U];  // NoTaps + BlockSize - 1, 32 + 20 - 1 plus some spare
    #endif

        q31_t m_dcState[4];

        bool m_pttInvert;
        q15_t m_rxLevel;
        bool m_rxInvert;
        bool m_txInvert;
        q15_t m_cwIdTXLevel;
        q15_t m_dmrTXLevel;
        q15_t m_p25TXLevel;
        q15_t m_nxdnTXLevel;

        bool m_detect;

        uint16_t m_adcOverflow;
        uint16_t m_dacOverflow;

        volatile uint32_t m_watchdog;

        bool m_lockout;

        uint64_t m_txLastActivityMs;

        bool m_cosPrev;
        bool m_cosInt;
        bool m_pttPrev;
        bool m_ptt;

        bool m_dmrModeToggle;
        bool m_dmrMode;
        bool m_p25ModeToggle;
        bool m_p25Mode;
        bool m_nxdnModeToggle;
        bool m_nxdnMode;

        bool m_debug;

        /**
         * @brief Starts hardware interrupts.
         */
        void startInt();
        /**
         * @brief 
         */
        bool getCOSInt();
        /**
         * @brief 
         * @param on 
         */
        void setPTTInt(bool on);
        /**
         * @brief 
         * @param on 
         */
        void setCOSInt(bool on);
        /**
         * @brief 
         * @param on 
         */
        void setDMRInt(bool on);
        /**
         * @brief 
         * @param on 
         */
        void setP25Int(bool on);
        /**
         * @brief 
         * @param on 
         */
        void setNXDNInt(bool on);
        /**
         * @brief 
         * @param dly 
         */
        void delayInt(unsigned int dly);
        /**
         * @brief Route one RX_BLOCK_SIZE block through the per-protocol FIR filter chain.
         * @param activeSamples DC-blocked (or raw) samples fed to protocol decoders.
         * @param blockSamples Raw scaled samples (used by DMR which skips the DC blocker).
         * @param blockRssi Per-sample RSSI values.
         * @param blockControl Per-sample control marks.
         */
        void processRxBlock(q15_t* activeSamples, q15_t* blockSamples, uint16_t* blockRssi, uint8_t* blockControl);
    };
} // namespace modem

#endif // __IO_H__
