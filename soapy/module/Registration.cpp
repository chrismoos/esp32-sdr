#include "Device.hpp"

#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Registry.hpp>

namespace Esp32Sdr {

namespace {

const size_t kMaxSerialLength = 63;
const char *const kLabel = "ESP32-S3 radio";

void forwardLog(int level, const char *message)
{
    SoapySDR::LogLevel soapyLevel = SOAPY_SDR_TRACE;
    switch (level)
    {
    case 1: soapyLevel = SOAPY_SDR_ERROR; break;
    case 2: soapyLevel = SOAPY_SDR_WARNING; break;
    case 3: soapyLevel = SOAPY_SDR_INFO; break;
    case 4: soapyLevel = SOAPY_SDR_DEBUG; break;
    default: break;
    }
    SoapySDR::log(soapyLevel, message);
}

SoapySDR::KwargsList find(const SoapySDR::Kwargs &args)
{
    const auto driver = args.find("driver");
    if (driver != args.end() && driver->second != kDriverKey) return {};
    esp32_sdr_set_log_handler(&forwardLog);
    char serial[kMaxSerialLength + 1] = "";
    const ArgList list(args);
    const int status = esp32_sdr_find(list.keys.data(), list.values.data(), list.keys.size(),
                                      serial, sizeof(serial));
    if (status < 0)
    {
        // Without a driver, the arguments can be for another module.
        SoapySDR::logf(driver != args.end() ? SOAPY_SDR_ERROR : SOAPY_SDR_DEBUG, "esp32: %s",
                       esp32_sdr_last_error());
    }
    if (status <= 0) return {};
    const auto wanted = args.find("serial");
    if (wanted != args.end() && !wanted->second.empty() && wanted->second != serial) return {};
    SoapySDR::Kwargs found;
    found["driver"] = kDriverKey;
    found["label"] = kLabel;
    found["product"] = kLabel;
    if (serial[0] != '\0') found["serial"] = serial;
    return {found};
}

SoapySDR::Device *make(const SoapySDR::Kwargs &args)
{
    esp32_sdr_set_log_handler(&forwardLog);
    return new Device(args);
}

SoapySDR::Registry registration(kDriverKey, &find, &make, SOAPY_SDR_ABI_VERSION);

}  // namespace

}  // namespace Esp32Sdr
