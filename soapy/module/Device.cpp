#include "Device.hpp"
#include "Formats.hpp"

#include <SoapySDR/Constants.h>
#include <SoapySDR/Errors.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>

#include <iterator>
#include <stdexcept>

namespace Esp32Sdr {

namespace {

const size_t kStreamMtu = 1024;
const char *const kGainElement = "GAIN";
const char *const kFrequencyComponent = "RF";
const char *const kClockSource = "internal";
const double kCommonRatesHz[] = {48e3,  96e3,  100e3, 125e3, 192e3, 200e3, 250e3,
                                 300e3, 350e3, 400e3, 500e3, 1e6,   1.2e6};

struct Stream {
    int direction;
    bool cs16;
    std::vector<float> scratch;
};

[[noreturn]] void fail()
{
    throw std::runtime_error(std::string("esp32: ") + esp32_sdr_last_error());
}

void check(int status)
{
    if (status != ESP32_SDR_OK) fail();
}

// SoapySDR's stream calls return codes, so the message is logged.
int streamStatus(long status)
{
    if (status == ESP32_SDR_ERROR) SoapySDR::logf(SOAPY_SDR_ERROR, "esp32: %s", esp32_sdr_last_error());
    return static_cast<int>(status);
}

Stream *asStream(SoapySDR::Stream *stream)
{
    return reinterpret_cast<Stream *>(stream);
}

const char *antenna(const int direction)
{
    return direction == SOAPY_SDR_TX ? "TX" : "RX";
}

}  // namespace

ArgList::ArgList(const SoapySDR::Kwargs &args)
{
    for (const auto &arg : args)
    {
        keys.push_back(arg.first.c_str());
        values.push_back(arg.second.c_str());
    }
}

Device::Device(const SoapySDR::Kwargs &args)
{
    const ArgList list(args);
    device_ = esp32_sdr_open(list.keys.data(), list.values.data(), list.keys.size());
    if (device_ == nullptr) fail();
}

Device::~Device() { esp32_sdr_close(device_); }

std::string Device::getDriverKey(void) const { return kDriverKey; }

std::string Device::getHardwareKey(void) const { return "ESP32-S3"; }

SoapySDR::Kwargs Device::getHardwareInfo(void) const
{
    SoapySDR::Kwargs info;
    info["rate_error_ppb"] = std::to_string(esp32_sdr_rate_error_ppb(device_));
    info["rx_to_tx_delay_ns"] = std::to_string(esp32_sdr_rx_to_tx_delay_ns());
    info["rx_has_own_oscillator"] = "true";
    return info;
}

size_t Device::getNumChannels(const int direction) const
{
    return direction == SOAPY_SDR_TX || esp32_sdr_has_receiver(device_) ? 1 : 0;
}

bool Device::getFullDuplex(const int, const size_t) const { return true; }

void Device::checkChannel(const int direction, const size_t channel) const
{
    if (channel >= getNumChannels(direction))
        throw std::out_of_range(std::string("esp32: no ") + antenna(direction) + " channel " +
                                std::to_string(channel));
}

std::vector<std::string> Device::getStreamFormats(const int, const size_t) const
{
    return {SOAPY_SDR_CF32, SOAPY_SDR_CS16};
}

std::string Device::getNativeStreamFormat(const int, const size_t, double &fullScale) const
{
    fullScale = 1.0;
    return SOAPY_SDR_CF32;
}

SoapySDR::Stream *Device::setupStream(const int direction, const std::string &format,
                                      const std::vector<size_t> &channels, const SoapySDR::Kwargs &)
{
    if (channels.size() > 1) throw std::invalid_argument("esp32: only one channel can stream");
    checkChannel(direction, channels.empty() ? 0 : channels[0]);
    if (format != SOAPY_SDR_CF32 && format != SOAPY_SDR_CS16)
        throw std::invalid_argument("esp32: unsupported stream format " + format);
    return reinterpret_cast<SoapySDR::Stream *>(new Stream{direction, format == SOAPY_SDR_CS16, {}});
}

void Device::closeStream(SoapySDR::Stream *handle)
{
    deactivateStream(handle, 0, 0);
    delete asStream(handle);
}

size_t Device::getStreamMTU(SoapySDR::Stream *) const { return kStreamMtu; }

int Device::activateStream(SoapySDR::Stream *handle, const int flags, const long long timeNs,
                           const size_t numElems)
{
    if (numElems != 0) return SOAPY_SDR_NOT_SUPPORTED;
    return streamStatus(esp32_sdr_activate(device_, asStream(handle)->direction,
                                           (flags & SOAPY_SDR_HAS_TIME) != 0, timeNs));
}

int Device::deactivateStream(SoapySDR::Stream *handle, const int, const long long)
{
    return streamStatus(esp32_sdr_deactivate(device_, asStream(handle)->direction));
}

int Device::readStream(SoapySDR::Stream *handle, void *const *buffs, const size_t numElems,
                       int &flags, long long &timeNs, const long timeoutUs)
{
    Stream *stream = asStream(handle);
    float *out = static_cast<float *>(buffs[0]);
    if (stream->cs16)
    {
        stream->scratch.resize(2 * numElems);
        out = stream->scratch.data();
    }
    flags = 0;
    const long status = esp32_sdr_read(device_, out, numElems, timeoutUs, &timeNs);
    if (status <= 0) return streamStatus(status);
    if (stream->cs16) cf32ToCs16(out, static_cast<int16_t *>(buffs[0]), static_cast<size_t>(status));
    flags = SOAPY_SDR_HAS_TIME;
    return static_cast<int>(status);
}

int Device::writeStream(SoapySDR::Stream *handle, const void *const *buffs, const size_t numElems,
                        int &flags, const long long timeNs, const long)
{
    Stream *stream = asStream(handle);
    const float *in = static_cast<const float *>(buffs[0]);
    if (stream->cs16)
    {
        stream->scratch.resize(2 * numElems);
        cs16ToCf32(static_cast<const int16_t *>(buffs[0]), stream->scratch.data(), numElems);
        in = stream->scratch.data();
    }
    const int hasTime = (flags & SOAPY_SDR_HAS_TIME) != 0;
    const int endOfBurst = (flags & SOAPY_SDR_END_BURST) != 0;
    return streamStatus(esp32_sdr_write(device_, in, numElems, hasTime, timeNs, endOfBurst));
}

int Device::readStreamStatus(SoapySDR::Stream *handle, size_t &chanMask, int &flags,
                             long long &timeNs, const long timeoutUs)
{
    if (asStream(handle)->direction != SOAPY_SDR_TX) return SOAPY_SDR_NOT_SUPPORTED;
    chanMask = 1;
    flags = 0;
    timeNs = 0;
    return streamStatus(esp32_sdr_tx_event(device_, timeoutUs));
}

std::vector<std::string> Device::listAntennas(const int direction, const size_t channel) const
{
    checkChannel(direction, channel);
    return {antenna(direction)};
}

void Device::setAntenna(const int direction, const size_t channel, const std::string &name)
{
    checkChannel(direction, channel);
    if (name != antenna(direction))
        throw std::invalid_argument("esp32: no antenna " + name + ". The only one is " +
                                    antenna(direction));
}

std::string Device::getAntenna(const int direction, const size_t channel) const
{
    checkChannel(direction, channel);
    return antenna(direction);
}

double Device::get(const int direction, const size_t channel, esp32_sdr_setting setting) const
{
    checkChannel(direction, channel);
    double value = 0.0;
    check(esp32_sdr_get(device_, direction, setting, &value));
    return value;
}

void Device::set(const int direction, const size_t channel, esp32_sdr_setting setting,
                 const double value)
{
    checkChannel(direction, channel);
    check(esp32_sdr_set(device_, direction, setting, value));
}

SoapySDR::Range Device::range(const int direction, const size_t channel,
                              esp32_sdr_setting setting) const
{
    checkChannel(direction, channel);
    esp32_sdr_range found{};
    check(esp32_sdr_get_range(device_, direction, setting, &found));
    return SoapySDR::Range(found.minimum, found.maximum);
}

std::vector<std::string> Device::listGains(const int, const size_t) const { return {kGainElement}; }

void Device::setGain(const int direction, const size_t channel, const double value)
{
    set(direction, channel, ESP32_SDR_GAIN, value);
}

void Device::setGain(const int direction, const size_t channel, const std::string &,
                     const double value)
{
    setGain(direction, channel, value);
}

double Device::getGain(const int direction, const size_t channel) const
{
    return get(direction, channel, ESP32_SDR_GAIN);
}

double Device::getGain(const int direction, const size_t channel, const std::string &) const
{
    return getGain(direction, channel);
}

SoapySDR::Range Device::getGainRange(const int direction, const size_t channel) const
{
    return range(direction, channel, ESP32_SDR_GAIN);
}

SoapySDR::Range Device::getGainRange(const int direction, const size_t channel,
                                     const std::string &) const
{
    return getGainRange(direction, channel);
}

void Device::setFrequency(const int direction, const size_t channel, const double frequency,
                          const SoapySDR::Kwargs &)
{
    set(direction, channel, ESP32_SDR_FREQUENCY_HZ, frequency);
}

void Device::setFrequency(const int direction, const size_t channel, const std::string &,
                          const double frequency, const SoapySDR::Kwargs &args)
{
    setFrequency(direction, channel, frequency, args);
}

double Device::getFrequency(const int direction, const size_t channel) const
{
    return get(direction, channel, ESP32_SDR_FREQUENCY_HZ);
}

double Device::getFrequency(const int direction, const size_t channel, const std::string &) const
{
    return getFrequency(direction, channel);
}

std::vector<std::string> Device::listFrequencies(const int, const size_t) const
{
    return {kFrequencyComponent};
}

SoapySDR::RangeList Device::getFrequencyRange(const int direction, const size_t channel) const
{
    return {range(direction, channel, ESP32_SDR_FREQUENCY_HZ)};
}

SoapySDR::RangeList Device::getFrequencyRange(const int direction, const size_t channel,
                                              const std::string &) const
{
    return getFrequencyRange(direction, channel);
}

void Device::setSampleRate(const int direction, const size_t channel, const double rate)
{
    set(direction, channel, ESP32_SDR_SAMPLE_RATE_HZ, rate);
}

double Device::getSampleRate(const int direction, const size_t channel) const
{
    return get(direction, channel, ESP32_SDR_SAMPLE_RATE_HZ);
}

std::vector<double> Device::listSampleRates(const int, const size_t) const
{
    return std::vector<double>(std::begin(kCommonRatesHz), std::end(kCommonRatesHz));
}

SoapySDR::RangeList Device::getSampleRateRange(const int direction, const size_t channel) const
{
    return {range(direction, channel, ESP32_SDR_SAMPLE_RATE_HZ)};
}

void Device::setBandwidth(const int direction, const size_t channel, const double bw)
{
    set(direction, channel, ESP32_SDR_BANDWIDTH_HZ, bw);
}

double Device::getBandwidth(const int direction, const size_t channel) const
{
    return get(direction, channel, ESP32_SDR_BANDWIDTH_HZ);
}

std::vector<double> Device::listBandwidths(const int direction, const size_t channel) const
{
    return listSampleRates(direction, channel);
}

SoapySDR::RangeList Device::getBandwidthRange(const int direction, const size_t channel) const
{
    return {range(direction, channel, ESP32_SDR_BANDWIDTH_HZ)};
}

// Some applications crash when this list is empty.
std::vector<std::string> Device::listClockSources(void) const { return {kClockSource}; }

std::string Device::getClockSource(void) const { return kClockSource; }

bool Device::hasHardwareTime(const std::string &what) const { return what.empty(); }

long long Device::getHardwareTime(const std::string &what) const
{
    if (!what.empty()) throw std::invalid_argument("esp32: no time source " + what);
    long long now = 0;
    check(esp32_sdr_time(device_, &now));
    return now;
}

}  // namespace Esp32Sdr
