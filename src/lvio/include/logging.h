#pragma once

#include "spdlog/spdlog.h"
#include "spdlog/async.h"
// #include "spdlog/stopwatch.h"
#include "spdlog/sinks/stdout_color_sinks.h"
#include "spdlog/sinks/basic_file_sink.h"
#include "spdlog/sinks/rotating_file_sink.h"
#include <spdlog/fmt/ostr.h> // support for user defined types
#include <iostream>

// this is for default log
static void init_spdlog(std::string path)
{

    spdlog::init_thread_pool(8192, 1);

    auto stdout_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    stdout_sink->set_level(spdlog::level::debug);

    auto file_sink = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(path + "log.txt", 1024 * 1024 * 10, 3);
    file_sink->set_level(spdlog::level::debug);

    std::vector<spdlog::sink_ptr> sinks{stdout_sink, file_sink};
    auto log = std::make_shared<spdlog::async_logger>("multiSinkLogger", sinks.begin(), sinks.end(), spdlog::thread_pool(), spdlog::async_overflow_policy::block);
    spdlog::register_logger(log);

    log->set_level(spdlog::level::debug);

    // format 
    // refer https://github.com/gabime/spdlog/wiki/3.-Custom-formatting
    log->set_pattern("[%Y-%m-%d %H:%M:%S] %^[%l]%$ [%!] %v");

    log->flush_on(spdlog::level::debug);

    spdlog::flush_every(std::chrono::seconds(3));

    spdlog::set_default_logger(log);
}

static std::shared_ptr<spdlog::logger> get_async_file_logger(std::string name)
{
    auto log = spdlog::get(name);
    if (!log)
    {

        log = spdlog::basic_logger_mt<spdlog::async_factory>(name, "logs/" + name + "/log.txt");
        log->set_level(spdlog::level::trace);
        log->flush_on(spdlog::level::trace);
        log->set_pattern("[%Y-%m-%d %H:%M:%S.%e] %^[%l]%$ [%t] [%s %!:%#] %v");
    }
    return log;
}

#define INITLOG(path) init_spdlog(path)

#define TRACE(...) SPDLOG_TRACE(__VA_ARGS__)
#define DEBUG(...) SPDLOG_DEBUG(__VA_ARGS__)
#define INFO(...) SPDLOG_INFO(__VA_ARGS__)
#define WARN(...) SPDLOG_WARN(__VA_ARGS__)
#define ERROR(...) SPDLOG_ERROR(__VA_ARGS__)
#define CRITICAL(...) SPDLOG_CRITICAL(__VA_ARGS__)

//create other log files
#define GETLOG(LOG_NAME) get_async_file_logger(LOG_NAME)

#define LOGGER_TRACE(logger, ...) SPDLOG_LOGGER_TRACE(logger, __VA_ARGS__)
#define LOGGER_DEBUG(logger, ...) SPDLOG_LOGGER_DEBUG(logger, __VA_ARGS__)
#define LOGGER_INFO(logger, ...) SPDLOG_LOGGER_INFO(logger, __VA_ARGS__)
#define LOGGER_WARN(logger, ...) SPDLOG_LOGGER_WARN(logger, __VA_ARGS__)
#define LOGGER_ERROR(logger, ...) SPDLOG_LOGGER_ERROR(logger, __VA_ARGS__)
#define LOGGER_CRITICAL(logger, ...) SPDLOG_LOGGER_CRITICAL(logger, __VA_ARGS__)

// macro for time
// #define LOGSW() spdlog::stopwatch()