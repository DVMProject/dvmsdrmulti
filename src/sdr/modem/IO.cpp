// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - MMDVM-IQ SDR Bridge
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 *  Copyright (C) 2015,2016,2017 Jonathan Naylor, G4KLX
 *  Copyright (C) 2015 Jim Mclaughlin, KI6ZUM
 *  Copyright (C) 2016 Colin Durbridge, G4EML
 *  Copyright (C) 2017-2026 Bryan Biedenkapp, N2PLL
 *
 */
#include "modem/IO.h"
#include "modem/Modem.h"
#include "common/Log.h"

#include <unistd.h>
#include <algorithm>
#include <chrono>

using namespace modem;

// ---------------------------------------------------------------------------
//  Constants
// ---------------------------------------------------------------------------

#define TX_HANG_MS 250U

// Generated using rcosdesign(0.2, 8, 5, 'sqrt') in MATLAB
static q15_t RRC_0_2_FILTER[] = {
    401, 104, -340, -731, -847, -553, 112, 909, 1472, 1450, 683, -675, -2144, -3040, -2706, -770, 2667, 6995,
    11237, 14331, 15464, 14331, 11237, 6995, 2667, -770, -2706, -3040, -2144, -675, 683, 1450, 1472, 909, 112,
    -553, -847, -731, -340, 104, 401, 0 };
const uint16_t RRC_0_2_FILTER_LEN = 42U;

#if defined(P25_RX_NORMAL_BOXCAR)
static q15_t BOXCAR_5_FILTER[] = { 12000, 12000, 12000, 12000, 12000, 0 };
#endif
#if defined(P25_RX_NARROW_BOXCAR)
static q15_t BOXCAR_5_FILTER[] = { 8000, 8000, 8000, 8000, 8000, 0 };
#endif
const uint16_t BOXCAR_5_FILTER_LEN = 6U;

#if defined(NXDN_BOXCAR_FILTER)
static q15_t BOXCAR_10_FILTER[] = { 6000, 6000, 6000, 6000, 6000, 6000, 6000, 6000, 6000, 6000 };
const uint16_t BOXCAR_10_FILTER_LEN = 10U;
#else
static q15_t NXDN_0_2_FILTER[] = {
    284, 198, 73, -78, -240, -393, -517, -590, -599, -533, -391, -181, 79, 364, 643, 880, 1041, 1097, 1026, 819,
    483, 39, -477, -1016, -1516, -1915, -2150, -2164, -1914, -1375, -545, 557, 1886, 3376, 4946, 6502, 7946, 9184,
    10134, 10731, 10935, 10731, 10134, 9184, 7946, 6502, 4946, 3376, 1886, 557, -545, -1375, -1914, -2164, -2150,
    -1915, -1516, -1016, -477, 39, 483, 819, 1026, 1097, 1041, 880, 643, 364, 79, -181, -391, -533, -599, -590,
    -517, -393, -240, -78, 73, 198, 284, 0
};
const uint16_t NXDN_0_2_FILTER_LEN = 82U;

static q15_t NXDN_ISINC_FILTER[] = {
    790, -1085, -1073, -553, 747, 2341, 3156, 2152, -893, -4915, -7834, -7536, -3102, 4441, 12354, 17394, 17394,
    12354, 4441, -3102, -7536, -7834, -4915, -893, 2152, 3156, 2341, 747, -553, -1073, -1085, 790
};
const uint16_t NXDN_ISINC_FILTER_LEN = 32U;
#endif

// Generated using [b, a] = butter(1, 0.001) in MATLAB
static q31_t DC_FILTER[] = { 3367972, 0, 3367972, 0, 2140747704, 0 };
const uint32_t DC_FILTER_STAGES = 1U;

// ---------------------------------------------------------------------------
//  Global Functions
// ---------------------------------------------------------------------------

static uint64_t monotonicMs()
{
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

// ---------------------------------------------------------------------------
//  Public Class Members
// ---------------------------------------------------------------------------

/* Initializes a new instance of the IO class. */

IO::IO(modem::Modem* modem, bool debug) :
    m_modem(modem),
    m_started(false),
    m_txBuffer(TX_RINGBUFFER_SIZE),
    m_link(debug),
    m_rrc_0_2_Filter(),
    m_boxcar_5_Filter(),
    m_dcFilter(),
    m_rrc_0_2_State(),
    m_boxcar_5_State(),
    m_dcState(),
    m_pttInvert(false),
    m_rxLevel(128 * 128),
    m_rxInvert(false),
    m_txInvert(false),
    m_cwIdTXLevel(128 * 128),
    m_dmrTXLevel(128 * 128),
    m_p25TXLevel(128 * 128),
    m_nxdnTXLevel(128 * 128),
    m_detect(false),
    m_adcOverflow(0U),
    m_dacOverflow(0U),
    m_watchdog(0U),
    m_lockout(false),
    m_txLastActivityMs(0U),
    m_cosPrev(false),
    m_cosInt(false),
    m_pttPrev(false),
    m_ptt(false),
    m_dmrModeToggle(false),
    m_dmrMode(false),
    m_p25ModeToggle(false),
    m_p25Mode(false),
    m_nxdnModeToggle(false),
    m_nxdnMode(false),
    m_debug(debug)
{
    ::memset(m_rrc_0_2_State, 0x00U, 70U * sizeof(q15_t));
    ::memset(m_boxcar_5_State, 0x00U, 30U * sizeof(q15_t));
    ::memset(m_dcState, 0x00U, 4U * sizeof(q31_t));

    m_rrc_0_2_Filter.numTaps = RRC_0_2_FILTER_LEN;
    m_rrc_0_2_Filter.pState  = m_rrc_0_2_State;
    m_rrc_0_2_Filter.pCoeffs = RRC_0_2_FILTER;

    m_boxcar_5_Filter.numTaps = BOXCAR_5_FILTER_LEN;
    m_boxcar_5_Filter.pState  = m_boxcar_5_State;
    m_boxcar_5_Filter.pCoeffs = BOXCAR_5_FILTER;

#if NXDN_BOXCAR_FILTER
    ::memset(m_boxcar_10_State, 0x00U, 40U * sizeof(q15_t));
    m_boxcar_10_Filter.numTaps = BOXCAR_10_FILTER_LEN;
    m_boxcar_10_Filter.pState  = m_boxcar_10_State;
    m_boxcar_10_Filter.pCoeffs = BOXCAR_10_FILTER;
#else
    ::memset(m_nxdn_0_2_State,   0x00U, 110U * sizeof(q15_t));
    ::memset(m_nxdn_ISinc_State, 0x00U, 60U  * sizeof(q15_t));
    m_nxdn_0_2_Filter.numTaps   = NXDN_0_2_FILTER_LEN;
    m_nxdn_0_2_Filter.pState    = m_nxdn_0_2_State;
    m_nxdn_0_2_Filter.pCoeffs   = NXDN_0_2_FILTER;
    m_nxdn_ISinc_Filter.numTaps = NXDN_ISINC_FILTER_LEN;
    m_nxdn_ISinc_Filter.pState  = m_nxdn_ISinc_State;
    m_nxdn_ISinc_Filter.pCoeffs = NXDN_ISINC_FILTER;
#endif

    m_dcFilter.numStages = DC_FILTER_STAGES;
    m_dcFilter.pState    = m_dcState;
    m_dcFilter.pCoeffs   = DC_FILTER;
    m_dcFilter.postShift = 0;
}

/* Finalizes an instance of the IO class. */

IO::~IO()
{
    m_link.close();
}

/* Starts air interface sampler. */

void IO::start()
{
    if (m_started)
        return;
    startInt();
    m_started = true;
    setMode();
}

/* Process samples from air interface (call from modem clock thread). */

void IO::process()
{
    if (!m_started)
        return;

    // two-second RX watchdog: revert to IDLE if protocol decoders stall
    if (m_watchdog >= 48000U) {
        if (m_modem->m_modemState == STATE_DMR || m_modem->m_modemState == STATE_P25 ||
            m_modem->m_modemState == STATE_NXDN) {
            if (m_modem->m_modemState == STATE_DMR && m_modem->m_tx)
                m_modem->m_dmrTX.setStart(false);
            m_modem->m_modemState = STATE_IDLE;
            setMode();
        }
        m_watchdog = 0U;
    }

    if (m_modem->m_cosLockoutEnable)
        m_lockout = getCOSInt();

    // tx hang: deassert PTT once host write activity stops for TX_HANG_MS
    const uint64_t nowMs = monotonicMs();
    if (m_modem->m_tx) {
        const bool hangExpired = (m_txLastActivityMs != 0U) && ((nowMs - m_txLastActivityMs) >= TX_HANG_MS);
        if (hangExpired) {
            uint32_t droppedLocal = 0U;
            int16_t dropSample = 0;
            uint8_t dropCtrl = MARK_NONE;
            while (m_txBuffer.get(dropSample, dropCtrl))
                droppedLocal++;

            const uint32_t droppedLink = m_link.clearTx();

            m_modem->m_tx = false;
            if (m_debug) {
                ::LogDebugEx(LOG_SDR, "IO::process()",
                    "TX hang expired, TX OFF (dropped pending local=%u, link=%u)",
                    droppedLocal, droppedLink);
            }
            setPTTInt(m_pttInvert ? true : false);
        }
    }

    // drain TX ring buffer into the MMDVM-Multi link queue
    {
        int16_t sample = 0;
        uint8_t ctrl = MARK_NONE;
        while (m_txBuffer.get(sample, ctrl))
            m_link.enqueueTx(sample, ctrl);
    }

    // drive one UDP exchange cycle (send TX reply / receive RX datagram)
    m_link.process();

    // consume all available RX blocks from the link and run the filter chain
    int16_t rawSamples[RX_BLOCK_SIZE];
    uint8_t rawControl[RX_BLOCK_SIZE];
    uint16_t rawRssi[RX_BLOCK_SIZE];

    while (m_link.readRx(rawSamples, rawControl, rawRssi, RX_BLOCK_SIZE) == RX_BLOCK_SIZE) {
        q15_t blockSamples[RX_BLOCK_SIZE];
        uint8_t blockControl[RX_BLOCK_SIZE] = { MARK_NONE, MARK_NONE };
        uint16_t blockRssi[RX_BLOCK_SIZE] = { 3U, 3U };

        for (int i = 0; i < RX_BLOCK_SIZE; i++) {
            if (m_detect && (rawSamples[i] == 0 || rawSamples[i] == 4095))
                m_adcOverflow++;

            q31_t scaled    = rawSamples[i] * m_rxLevel;
            blockSamples[i] = q15_t(__SSAT((scaled >> 15), 16));
            if (m_rxInvert)
                blockSamples[i] = -blockSamples[i];
            blockControl[i] = rawControl[i];
            blockRssi[i]    = rawRssi[i];
        }

        if (m_lockout)
            continue;

        // optional DC blocker (mirrors MMDVM-IQ USE_DCBLOCKER path)
        q15_t dcSamples[RX_BLOCK_SIZE];
        q15_t* activeSamples = blockSamples;
        if (m_modem->m_dcBlockerEnable) {
            q31_t q31Samples[RX_BLOCK_SIZE];
            ::arm_q15_to_q31(blockSamples, q31Samples, RX_BLOCK_SIZE);

            q31_t dcValues[RX_BLOCK_SIZE];
            ::arm_biquad_cascade_df1_q31(&m_dcFilter, q31Samples, dcValues, RX_BLOCK_SIZE);

            q31_t dcLevel = 0;
            for (int i = 0; i < RX_BLOCK_SIZE; i++)
                dcLevel += dcValues[i];
            dcLevel /= RX_BLOCK_SIZE;

            q15_t offset = q15_t(__SSAT((dcLevel >> 16), 16));
            for (int i = 0; i < RX_BLOCK_SIZE; i++)
                dcSamples[i] = blockSamples[i] - offset;
            activeSamples = dcSamples;
        }

        if (m_modem->m_modemState == STATE_IDLE) {
            if (m_modem->m_p25Enable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
                ::arm_fir_fast_q15(&m_boxcar_5_Filter, activeSamples, c4fmSamples, RX_BLOCK_SIZE);
                m_modem->m_p25RX.samples(c4fmSamples, blockRssi, RX_BLOCK_SIZE);
            }
            if (m_modem->m_dmrEnable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
                ::arm_fir_fast_q15(&m_rrc_0_2_Filter, blockSamples, c4fmSamples, RX_BLOCK_SIZE);
                if (m_modem->m_duplex)
                    m_modem->m_dmrIdleRX.samples(c4fmSamples, RX_BLOCK_SIZE);
                else
                    m_modem->m_dmrDMORX.samples(c4fmSamples, blockRssi, RX_BLOCK_SIZE);
            }
            if (m_modem->m_nxdnEnable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
#if NXDN_BOXCAR_FILTER
                ::arm_fir_fast_q15(&m_boxcar_10_Filter, activeSamples, c4fmSamples, RX_BLOCK_SIZE);
#else
                q15_t rcSamples[RX_BLOCK_SIZE];
                ::arm_fir_fast_q15(&m_nxdn_0_2_Filter, activeSamples, rcSamples, RX_BLOCK_SIZE);
                ::arm_fir_fast_q15(&m_nxdn_ISinc_Filter, rcSamples, c4fmSamples, RX_BLOCK_SIZE);
#endif
                m_modem->m_nxdnRX.samples(c4fmSamples, blockRssi, RX_BLOCK_SIZE);
            }
        }
        else if (m_modem->m_modemState == STATE_DMR) {
            if (m_modem->m_dmrEnable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
                ::arm_fir_fast_q15(&m_rrc_0_2_Filter, blockSamples, c4fmSamples, RX_BLOCK_SIZE);
                if (m_modem->m_duplex) {
                    if (m_modem->m_tx)
                        m_modem->m_dmrRX.samples(c4fmSamples, blockRssi, blockControl, RX_BLOCK_SIZE);
                    else
                        m_modem->m_dmrIdleRX.samples(c4fmSamples, RX_BLOCK_SIZE);
                } else {
                    m_modem->m_dmrDMORX.samples(c4fmSamples, blockRssi, RX_BLOCK_SIZE);
                }
            }
        }
        else if (m_modem->m_modemState == STATE_P25) {
            if (m_modem->m_p25Enable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
                ::arm_fir_fast_q15(&m_boxcar_5_Filter, activeSamples, c4fmSamples, RX_BLOCK_SIZE);
                m_modem->m_p25RX.samples(c4fmSamples, blockRssi, RX_BLOCK_SIZE);
            }
        }
        else if (m_modem->m_modemState == STATE_NXDN) {
            if (m_modem->m_nxdnEnable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
#if NXDN_BOXCAR_FILTER
                ::arm_fir_fast_q15(&m_boxcar_10_Filter, activeSamples, c4fmSamples, RX_BLOCK_SIZE);
#else
                q15_t rcSamples[RX_BLOCK_SIZE];
                ::arm_fir_fast_q15(&m_nxdn_0_2_Filter, activeSamples, rcSamples, RX_BLOCK_SIZE);
                ::arm_fir_fast_q15(&m_nxdn_ISinc_Filter, rcSamples, c4fmSamples, RX_BLOCK_SIZE);
#endif
                m_modem->m_nxdnRX.samples(c4fmSamples, blockRssi, RX_BLOCK_SIZE);
            }
        }
        else if (m_modem->m_modemState == STATE_RSSI_CAL) {
            m_modem->m_calRSSI.samples(blockRssi, RX_BLOCK_SIZE);
        }

        m_watchdog++;
    }
}

/* Write samples to air interface. */

void IO::write(DVM_STATE mode, q15_t* samples, uint16_t length, const uint8_t* control)
{
    if (!m_started)
        return;
    if (m_lockout)
        return;

    if (!m_modem->m_tx) {
        m_modem->m_tx = true;
        m_txLastActivityMs = monotonicMs();
        if (m_debug)
            ::LogDebugEx(LOG_SDR, "IO::write()", "TX ON");
        setPTTInt(m_pttInvert ? false : true);
    }

    q15_t txLevel;
    switch (mode) {
    case STATE_DMR:
        txLevel = m_dmrTXLevel;
        break;
    case STATE_P25:
        txLevel = m_p25TXLevel;
        break;
    case STATE_NXDN:
        txLevel = m_nxdnTXLevel;
        break;
    default:
        txLevel = m_cwIdTXLevel;
        break;
    }

    for (uint16_t i = 0U; i < length; i++) {
        q31_t res1 = samples[i] * txLevel;
        q15_t res2 = q15_t(__SSAT((res1 >> 15), 16));

        if (res2 >= 4095 || res2 <= -4095)
            m_dacOverflow++;

        if (m_txInvert)
            res2 = -res2;

        m_txBuffer.put(res2, control != NULL ? control[i] : MARK_NONE);
    }

    m_txLastActivityMs = monotonicMs();
}

/* Helper to get how much TX space is available. */

uint16_t IO::getSpace() const
{
    return m_txBuffer.getSpace();
}

void IO::setDecode(bool dcd)
{
    if (dcd != m_modem->m_dcd)
        setCOSInt(dcd ? true : false);
    m_modem->m_dcd = dcd;
}

void IO::setADCDetection(bool detect)
{
    m_detect = detect;
}

/* Helper to set the modem air interface state. */

void IO::setMode()
{
    DVM_STATE relativeState = m_modem->m_modemState;
    if (m_modem->m_serial.isCalState(m_modem->m_modemState))
        relativeState = m_modem->m_serial.calRelativeState(m_modem->m_modemState);

    m_modem->writeDebug("IO::setMode() setting modem state", m_modem->m_modemState, relativeState);
    m_modem->writeDebug("IO::setMode() setting lights", relativeState == STATE_DMR, relativeState == STATE_P25, relativeState == STATE_NXDN);
    setDMRInt(relativeState == STATE_DMR);
    setP25Int(relativeState == STATE_P25);
    setNXDNInt(relativeState == STATE_NXDN);
}

/* Helper to assert radio PTT. */

void IO::setTransmit()
{
    if (m_modem->m_tx)
        return;
    m_modem->m_tx = true;
    m_txLastActivityMs = monotonicMs();
    if (m_debug)
        ::LogDebugEx(LOG_SDR, "IO::setTransmit()", "TX ON");
    setPTTInt(m_pttInvert ? false : true);
}

/* Sets various air interface parameters. */

void IO::setParameters(bool rxInvert, bool txInvert, bool pttInvert, uint8_t rxLevel,
    uint8_t cwIdTXLevel, uint8_t dmrTXLevel, uint8_t p25TXLevel, uint8_t nxdnTXLevel)
{
    m_pttInvert = pttInvert;
    m_rxInvert = rxInvert;
    m_txInvert = txInvert;
    m_rxLevel = q15_t(rxLevel * 128);
    m_cwIdTXLevel = q15_t(cwIdTXLevel * 128);
    m_dmrTXLevel = q15_t(dmrTXLevel * 128);
    m_p25TXLevel = q15_t(p25TXLevel * 128);
    m_nxdnTXLevel = q15_t(nxdnTXLevel * 128);

    ::LogInfoEx(LOG_SDR, "Modem %u (%s), rxLevel = %u, cwIdTX = %u, dmrTX = %u, p25TX = %u, nxdnTX = %u, rxInvert = %u, txInvert = %u",
        m_modem->m_modemId, m_modem->m_modemPty.c_str(),
        m_rxLevel, m_cwIdTXLevel, m_dmrTXLevel, m_p25TXLevel, m_nxdnTXLevel,
        (unsigned)m_rxInvert, (unsigned)m_txInvert);
}

void IO::setRXLevel(uint8_t rxLevel)
{
    m_rxLevel = q15_t(rxLevel * 128);
}

/* Configure the per-modem UDP endpoints for MMDVM-Multi. */

void IO::setMultiAddress(const std::string& localAddr, uint16_t localPort, const std::string& multiAddr, uint16_t multiPort)
{
    m_link.setAddress(localAddr, localPort, multiAddr, multiPort);
}

/* Helper to get the state of the ADC and DAC overflow flags. */

void IO::getOverflow(bool& adcOverflow, bool& dacOverflow)
{
    adcOverflow = m_adcOverflow > 0U;
    dacOverflow = m_dacOverflow > 0U;
    m_adcOverflow = 0U;
    m_dacOverflow = 0U;
}

/* Flag indicating the TX ring buffer has overflowed. */

bool IO::hasTXOverflow()
{
    return m_txBuffer.hasOverflowed();
}

/* Flag indicating the RX ring buffer has overflowed. */

bool IO::hasRXOverflow()
{
    return m_link.hasRxOverflowed();
}

/* Flag indicating the air interface is locked out from transmitting. */
    
bool IO::hasLockout() const
{
    return m_lockout;
}

/* */

void IO::resetWatchdog()
{
    m_watchdog = 0U;
}

/* */

uint32_t IO::getWatchdog()
{
    return m_watchdog;
}

/* Helper to get the CPU type the firmware is running on. */

uint8_t IO::getCPU() const
{
    return CPU_TYPE_NATIVE_SDR;
}

/* Helper to get the unique identifier for the air interface. */

void IO::getUDID(uint8_t* buffer)
{
    /* stub */
}

/* Helper to reset the microcontroller unit (MCU). */

void IO::resetMCU()
{
    /* not supported for MMDVM-Multi bridge */
}

// ---------------------------------------------------------------------------
//  Private Class Members
// ---------------------------------------------------------------------------

/* Open the MMDVM-Multi UDP socket. */

void IO::startInt()
{
    ::LogInfoEx(LOG_SDR, "Modem %u (%s) opening MMDVM-Multi UDP link...",
        m_modem->m_modemId, m_modem->m_modemPty.c_str());

    if (!m_link.open()) {
        ::LogFatal(LOG_SDR, "Modem %u (%s) failed to open MMDVM-Multi UDP socket",
            m_modem->m_modemId, m_modem->m_modemPty.c_str());
        ::LogFinalise();
        exit(-1);
    }
}

/* */

bool IO::getCOSInt() 
{ 
    return m_cosInt; 
}

/* */

void IO::setPTTInt(bool on) 
{ 
    m_ptt = on; 
}

/* */

void IO::setCOSInt(bool on)
{ 
    m_cosInt = on; 
}

/* */

void IO::setDMRInt(bool on)
{
    if (on != m_dmrMode) 
        m_dmrModeToggle = true;
    m_dmrMode = on;
}

/* */

void IO::setP25Int(bool on)
{
    if (on != m_p25Mode)
        m_p25ModeToggle = true;
    m_p25Mode = on;
}

/* */

void IO::setNXDNInt(bool on)
{
    if (on != m_nxdnMode)
        m_nxdnModeToggle = true;
    m_nxdnMode = on;
}

/* */

void IO::delayInt(unsigned int dly)
{
    ::usleep(dly * 1000U);
}

