/*
 * OpenVINS: An Open Platform for Visual-Inertial Research
 * Copyright (C) 2018-2023 Patrick Geneva
 * Copyright (C) 2018-2023 Guoquan Huang
 * Copyright (C) 2018-2023 OpenVINS Contributors
 * Copyright (C) 2018-2019 Kevin Eckenhoff
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * Modified for Xingji VIO, 2026-12-29. See NOTICE.md for provenance.
 */

#include "xingji/support/console_language.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/diagnostics/frame_console.hpp"
#include <cstdio>
#include <cstdlib>

#ifdef __ANDROID__
#include <android/log.h>
#define LOG_TAG "Xingji VIO"
#endif

using namespace xingji::sensing;

// Need to define the static variable for everything to work
Logger::PrintLevel Logger::current_print_level = PrintLevel::INFO;

void Logger::set_level(const std::string& level) {
    if (level == "ALL")
        set_level(PrintLevel::ALL);
    else if (level == "DEBUG")
        set_level(PrintLevel::DEBUG);
    else if (level == "INFO")
        set_level(PrintLevel::INFO);
    else if (level == "WARNING")
        set_level(PrintLevel::WARNING);
    else if (level == "ERROR")
        set_level(PrintLevel::ERROR);
    else if (level == "SILENT")
        set_level(PrintLevel::SILENT);
    else {
        std::cout << "Invalid print level requested: " << level << std::endl;
        std::cout << "Valid levels are: ALL, DEBUG, INFO, WARNING, ERROR, SILENT" << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

void Logger::set_level(PrintLevel level) {
    Logger::current_print_level = level;
    std::cout << XINGJI_TEXT("Setting printing level to: ", "日志级别：");
    switch (current_print_level) {
    case PrintLevel::ALL:
        std::cout << XINGJI_TEXT("ALL", "全部");
        break;
    case PrintLevel::DEBUG:
        std::cout << XINGJI_TEXT("DEBUG", "调试");
        break;
    case PrintLevel::INFO:
        std::cout << XINGJI_TEXT("INFO", "常规信息");
        break;
    case PrintLevel::WARNING:
        std::cout << XINGJI_TEXT("WARNING", "警告");
        break;
    case PrintLevel::ERROR:
        std::cout << XINGJI_TEXT("ERROR", "错误");
        break;
    case PrintLevel::SILENT:
        std::cout << XINGJI_TEXT("SILENT", "静默");
        break;
    default:
        std::cout << std::endl;
        std::cout << "Invalid print level requested: " << level << std::endl;
        std::cout << "Valid levels are: ALL, DEBUG, INFO, WARNING, ERROR, SILENT" << std::endl;
        std::exit(EXIT_FAILURE);
    }
    std::cout << std::endl;
}

void Logger::debugPrint(PrintLevel level, const char location[], const char line[], const char* format, ...) {
    // Only print for the current debug level
    if (static_cast<int>(level) < static_cast<int>(Logger::current_print_level)) {
        return;
    }

    FrameTimer logging(FramePerformance::current(), &FramePerformance::log_ms);

#ifdef __ANDROID__
    // Use Android logging on Android
    android_LogPriority log_priority;
    switch (level) {
    case PrintLevel::ALL:
    case PrintLevel::DEBUG:
        log_priority = ANDROID_LOG_DEBUG;
        break;
    case PrintLevel::INFO:
        log_priority = ANDROID_LOG_INFO;
        break;
    case PrintLevel::WARNING:
        log_priority = ANDROID_LOG_WARN;
        break;
    case PrintLevel::ERROR:
        log_priority = ANDROID_LOG_ERROR;
        break;
    default:
        log_priority = ANDROID_LOG_INFO;
        break;
    }

    // Build the message with location info if DEBUG level
    char location_str[256] = {0};
    if (static_cast<int>(Logger::current_print_level) <= static_cast<int>(Logger::PrintLevel::DEBUG)) {
        std::string path(location);
        std::string base_filename = path.substr(path.find_last_of("/\\") + 1);
        if (base_filename.size() > MAX_FILE_PATH_LEGTH) {
            snprintf(location_str, sizeof(location_str), "%s:%s ",
                     base_filename.substr(base_filename.size() - MAX_FILE_PATH_LEGTH, base_filename.size())
                         .c_str(),
                     line);
        } else {
            snprintf(location_str, sizeof(location_str), "%s:%s ", base_filename.c_str(), line);
        }
    }

    // Format the message
    va_list args;
    va_start(args, format);
    char formatted_msg[1024];
    vsnprintf(formatted_msg, sizeof(formatted_msg), format, args);
    va_end(args);

    // Log to Android logcat
    __android_log_print(log_priority, LOG_TAG, "%s%s", location_str, formatted_msg);
#else
    // Do not let routine estimator output wait for a terminal/pipe/SSH reader.
    // Fatal/error output remains synchronous (some callers exit immediately).
    auto* capture = FrameConsole::current();
    if (capture && level < PrintLevel::ERROR) {
        char prefix[96] = {};
        if (Logger::current_print_level <= PrintLevel::DEBUG) {
            const std::string path(location);
            const auto name = path.substr(path.find_last_of("/\\") + 1);
            std::snprintf(prefix, sizeof(prefix), "%s:%s ",
                          name.c_str() +
                              (name.size() > MAX_FILE_PATH_LEGTH ? name.size() - MAX_FILE_PATH_LEGTH : 0),
                          line);
        }
        va_list args;
        va_start(args, format);
        capture->append(prefix, format, args);
        va_end(args);
        return;
    }
    // Use standard printf on non-Android platforms
    // Print the location info first for our debug output
    // Truncate the filename to the max size for the filepath
    if (static_cast<int>(Logger::current_print_level) <= static_cast<int>(Logger::PrintLevel::DEBUG)) {
        std::string path(location);
        std::string base_filename = path.substr(path.find_last_of("/\\") + 1);
        if (base_filename.size() > MAX_FILE_PATH_LEGTH) {
            printf("%s",
                   base_filename.substr(base_filename.size() - MAX_FILE_PATH_LEGTH, base_filename.size())
                       .c_str());
        } else {
            printf("%s", base_filename.c_str());
        }
        printf(":%s ", line);
    }

    // Print the rest of the args
    va_list args;
    va_start(args, format);
    vprintf(format, args);
    va_end(args);
#endif
}

#ifndef __ANDROID__
// Implementation of custom assert function (only for non-Android platforms)
extern "C" void __assert(const char* msg, const char* file, int line) {
    fprintf(stderr, "Assertion failed: %s\n", msg);
    fprintf(stderr, "  at %s:%d\n", file, line);
    std::abort();
}
#endif
