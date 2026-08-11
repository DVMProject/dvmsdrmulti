// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - SDR Multi Runtime
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 *  Copyright (C) 2026 Bryan Biedenkapp, N2PLL
 *
 */
/**
 * @file Multi.h
 * @ingroup modem_fw
 * @file Multi.cpp
 * @ingroup modem_fw
 */
#if !defined(__MULTI_H__)
#define __MULTI_H__

#include "Defines.h"
#include "common/yaml/Yaml.h"

#include <string>
#include <vector>
#include <mutex>

// ---------------------------------------------------------------------------
//  Class Declaration
// ---------------------------------------------------------------------------

/**
 * @brief This class implements the core service logic.
 * @ingroup modem_fw
 */
class HOST_SW_API Multi {
public:
    /**
     * @brief Initializes a new instance of the Multi class.
     * @param confFile Full-path to the configuration file.
     */
    Multi(const std::string& confFile);
    /**
     * @brief Finalizes a instance of the Multi class.
     */
    ~Multi();

    /**
     * @brief Executes the main host processing loop.
     * @returns int Zero if successful, otherwise error occurred.
     */
    int run();

private:
    const std::string& m_confFile;
    yaml::Node m_conf;

    std::vector<modem::Modem*> m_modems;

    static bool s_running;
    bool m_trace;
    bool m_debug;

    /**
     * @brief Reads basic configuration parameters from the INI.
     * @returns bool True, if configuration was read successfully, otherwise false.
     */
    bool readParams();
    /**
     * @brief Initializes the virtual modems.
     * @returns bool True, if the modems were initialized successfully, otherwise false.
     */
    bool createModems();
};

#endif // __MULTI_H__
