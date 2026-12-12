#include <uhd/convert.hpp>
#include <uhd/usrp/multi_usrp.hpp>
#include <uhd/utils/cast.hpp>
#include <uhd/utils/safe_main.hpp>
#include <uhd/utils/thread.hpp>
#include <boost/algorithm/string.hpp>
#include <boost/format.hpp>
#include <boost/program_options.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <complex>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

// following benchmark_rate.cpp, using the same namespace and start_time_type for consistency
namespace po = boost::program_options;
using namespace std::chrono_literals;

namespace {
    constexpr auto CLOCK_TIMEOUT = 1000ms; // 1000mS timeout for external clock locking
}

using start_time_type = std::chrono::time_point<std::chrono::steady_clock>;

inline auto time_delta(const start_time_type& ref_time)
{
    return std::chrono::steady_clock::now() - ref_time;
}

inline std::string time_delta_str(const start_time_type& ref_time)
{
    const auto delta   = time_delta(ref_time);
    const auto hours   = std::chrono::duration_cast<std::chrono::hours>(delta);
    const auto minutes = std::chrono::duration_cast<std::chrono::minutes>(delta - hours);
    const auto seconds =
        std::chrono::duration_cast<std::chrono::seconds>(delta - hours - minutes);
    const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(
        delta - hours - minutes - seconds);

    return str(boost::format("%02d:%02d:%02d.%03d") % hours.count() % minutes.count()
               % seconds.count() % (milliseconds.count()));
}

// Host time at program start, for the [%s] log prefix. One for the whole process, so
// log times keep counting across restarts of the workers.
const start_time_type start_time = std::chrono::steady_clock::now();

#define NOW() (time_delta_str(start_time))

#pragma region CONFIG

// The radar parameters. Plain values only: no device, no threads. The values below are
// the hard-coded defaults for now; they will come from RadarKit's preferences later.
// A transceiver keeps its own copy, so the caller can change this object freely and
// hand it over with transceiver::reconfigure().
class radar_config
{
public:
    int verbose;
    std::string args = "type:n3xx,addr=192.168.10.2,master_clock_rate=125e6";

    // Changing the decimation also changes tx_delay and rx_delay: measure them again.
    int rx_decimation = 64;
    int tx_decimation = 64;

    double freq        = 50.0e6;  // RF frequency in Hz, snapped by tune_freq()
    double prf         = 1475.0;  // pulse repetition frequency in Hz
    double pulse_width = 80.0e-6; // transmit pulse width in seconds

    // Send the TX bursts. false runs RX (and the trigger) only
    bool tx_enable = true;

    // Frequency (GHz) | Maximum Output Power (dBm) when all amplifiers are enabled
    // 0.01 – 0.5      | 16
    // 0. 5 – 1        | 18
    // 1 – 4           | 18
    // 4 – 6           | 12
    bool tx_amp    = true; // keep the TX amplifier stage in the path at every gain (see setup())
    double tx_gain = 10.0; // in dB

    // Transmit delay. The time from a burst starting at the radio to its
    // RF appearing at the TX/RX port, mostly the DUC filter delay.
    // Changes with the decimation.
    double tx_delay = 10.7e-6;

    // RX gain, 0 to 75 dB on the N310. As with TX, the driver splits it across stages: the
    // AD9371 attenuator ("rfic"), the DSA ("dsa") and the LNA ("amp").
    double rx_gain = 20.0; // in dB

    // RX delay. This is the time from the start of a burst to the appearance of the first
    // signal in the RX stream. It includes the DUC delay, the analog path, and the DDC delay.
    // Measured with plot_rx.py. Changes with the decimation.
    double rx_delay = 23e-6;

    // GPIO trigger timing. The trigger rises trigger_lead before the RF and falls when the RF ends.
    double trigger_lead = 0.2e-6;

    // Transmit waveform name
    std::string waveform = "lfm";

    // Health monitoring (see monitor_sensors()): how often to read the sensors, and the
    // motherboard temperature above which to warn.
    double sensor_interval = 5.0;  // in seconds
    double temp_limit      = 70.0; // in deg C
};

#pragma endregion

#pragma region TRANSCEIVER

// Owns the device and the worker threads, and applies a radar_config to them.
//
//   transceiver trx(cfg);  // open the device, set the clock and time source
//   trx.setup();           // rates, antennas, tuning, gains
//   trx.start();           // pick t0, start the RX, TX and trigger workers
//   ...
//   trx.stop();            // stop and join the workers
//
// The configuration never changes while the workers run: they read cfg without locks.
// To change it, reconfigure() stops the workers, applies the new values and starts
// again. A restart costs the 1 s margin before t0 (see start()).
class transceiver
{
public:
    explicit transceiver(const radar_config& config);
    ~transceiver();

    transceiver(const transceiver&)            = delete;
    transceiver& operator=(const transceiver&) = delete;

    void setup();
    void start();
    void stop();
    void reconfigure(const radar_config& config);

    // Values derived from the configuration. They live here, not in radar_config, because
    // they depend on the sample rates the device actually set, which setup() reads back.
    // TX and RX must agree on prt_samps() and pulse_samps(), or the RX pulse boundaries
    // drift away from the TX pulses: compute them only here.

    // The rates actually set, after UHD coerces them. Valid after setup().
    double tx_rate() const { return checked_rate(tx_rate_); }
    double rx_rate() const { return checked_rate(rx_rate_); }

    // PRT and pulse width in whole samples. plot_rx.py uses round() to match.
    size_t prt_samps() const { return size_t(std::llround(tx_rate() / cfg.prf)); }
    size_t pulse_samps() const { return size_t(std::llround(cfg.pulse_width * tx_rate())); }

    // Range zero in whole RX samples (45 at decimation 64), so the RX stream's sample
    // times stay on the same grid as the range gates.
    size_t rx_delay_samps() const { return size_t(std::llround(cfg.rx_delay * rx_rate())); }

    // Pulse-to-pulse phase. Pulse k starts at sample k * prt_samps, so between pulses the
    // carrier advances freq * prt_samps / rate cycles. For every pulse to leave with the
    // same RF phase, that must be a whole number. Making freq an integer multiple of the
    // sample rate guarantees it for any PRT: the carrier then completes whole cycles in
    // every sample, so any sample is a valid start. (Being a multiple of the 10 MHz
    // reference is not enough: 10 MHz * 1953 / 1.953125 Msps = 9999.36 cycles.)
    double tune_freq() const { return std::round(cfg.freq / tx_rate()) * tx_rate(); }

private:
    // The workers are const: while they run, nothing in the transceiver changes except
    // want_active, which is atomic. (const does not reach the device behind usrp.)
    void rx_worker() const;
    void tx_worker() const;
    void trig_worker() const;

    double snap_lowband_lo(double freq, size_t ch, bool tx) const;
    void monitor_sensors() const;

    static double checked_rate(double rate)
    {
        if (rate <= 0.0) {
            throw std::logic_error("transceiver: call setup() before using the sample rates");
        }
        return rate;
    }

    radar_config cfg;
    uhd::usrp::multi_usrp::sptr usrp;

    double tx_rate_ = 0.0; // set by setup()
    double rx_rate_ = 0.0; // set by setup()
    uhd::time_spec_t t0;   // device time of the first pulse, set by start()

    std::atomic<bool> want_active{false};
    std::vector<std::thread> threads;
};

#pragma endregion

#pragma region TX_MSG

// TX errors are not returned by send(). The device reports them asynchronously, so a
// separate loop reads them with recv_async_msg(). Each channel reports separately.
void tx_async_worker(uhd::tx_streamer::sptr tx_stream, std::atomic<bool>& want_active)
{
    // Counted per channel (amd.channel is the streamer channel index), so a channel
    // that is not transmitting shows up as missing ACKs.
    const size_t num_channels = tx_stream->get_num_channels();
    std::vector<size_t> ack_count(num_channels, 0);
    std::vector<size_t> underflow_count(num_channels, 0);
    std::vector<size_t> seq_error_count(num_channels, 0);
    std::vector<size_t> late_count(num_channels, 0);
    size_t other_count = 0;

    uhd::async_metadata_t amd;
    while (want_active) {
        if (!tx_stream->recv_async_msg(amd, 0.1)) {
            continue; // timed out, nothing to report
        }
        if (amd.channel >= num_channels) {
            other_count++;
            continue;
        }
        const size_t ch = amd.channel;
        switch (amd.event_code) {
            case uhd::async_metadata_t::EVENT_CODE_BURST_ACK:
                // a burst (one pulse) finished on this channel
                ack_count[ch]++;
                break;
            case uhd::async_metadata_t::EVENT_CODE_UNDERFLOW:
            case uhd::async_metadata_t::EVENT_CODE_UNDERFLOW_IN_PACKET:
                // ran out of samples in the middle of a burst
                underflow_count[ch]++;
                break;
            case uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR:
            case uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR_IN_BURST:
                // a packet was lost between host and device
                seq_error_count[ch]++;
                break;
            case uhd::async_metadata_t::EVENT_CODE_TIME_ERROR:
                // a burst arrived after its time_spec had passed
                late_count[ch]++;
                if (late_count[ch] <= 5) {
                    std::cerr << boost::format("[%s] TX late on ch %u at device time %.6f s")
                                 % NOW() % amd.channel % amd.time_spec.get_real_secs()
                              << std::endl;
                }
                break;
            default:
                other_count++;
                break;
        }
    }

    for (size_t ch = 0; ch < num_channels; ch++) {
        // Report the count of each type of event for each channel
        std::cout << boost::format("[%s] TX ch %u: burst ACKs = %u (one per pulse), underflow = %u, seq_error = %u, late = %u")
                     % NOW() % ch % ack_count[ch] % underflow_count[ch] % seq_error_count[ch] % late_count[ch]
                  << std::endl;
    }
    if (other_count) {
        std::cout << boost::format("[%s] TX other events = %u") % NOW() % other_count << std::endl;
    }
}

#pragma endregion

#pragma region TX

// Sends one timed burst per pulse: pulse k leaves the antenna at device time
// t0 + k * PRT. With end_of_burst set on every pulse, the radio outputs zeros between
// pulses, so the gaps are not underflows.
void transceiver::tx_worker() const
{
    // One PRT, in TX samples at the host rate (not to scale). Each pulse is one burst:
    // the waveform followed by a zero tail. After the burst, the radio outputs zeros
    // on its own until the next burst.
    //
    //   k * period                                                (k + 1) * period
    //   v                                                         v
    //   +---------------+                                         +---------------+
    //   |    waveform   |   zeros   |  idle: radio outputs 0      |    waveform   |
    //   +               +-----------+-----------------------------+               +--
    //   |<--- width --->|<- tail -->|
    //   |<--------- burst --------->|
    //   |<----------------------- period ------------------------>|

    const size_t period = prt_samps();
    const size_t width  = pulse_samps();

    if (cfg.verbose > 1) {
        std::cout << boost::format("[%s] Creating the TX streamer...") % NOW() << std::endl;
    }

    uhd::set_thread_priority_safe(1.0F, true);

    uhd::stream_args_t tx_stream_args("fc32", "sc16");
    tx_stream_args.channels = {0, 1};
    tx_stream_args.args = uhd::device_addr_t(cfg.args);
    uhd::tx_streamer::sptr tx_stream = usrp->get_tx_stream(tx_stream_args);
    const size_t num_channels = tx_stream->get_num_channels();
    const double rate = tx_rate();

    if (cfg.verbose > 1) {
        std::cout << boost::format("[%s] TX rate %f Msps, PRT %u samples (%.4f kHz), pulsewidth %u samples (%.4f us) on %u channels")
                     % NOW() % (rate * 1e-6) % period % (rate / period * 1e-3)
                     % width % (width / rate * 1e6) % num_channels
                  << std::endl;
    }

    // Zero tail to flush the DUC. Below the master clock rate, the FPGA's DUC interpolates
    // the host samples up to 125 Msps with half-band and CIC filters.
    const size_t tail  = 32;
    const size_t burst = width + tail;
    std::vector<std::complex<float>> pulse(burst, {0.0F, 0.0F});

    if (burst > period) {
        throw std::runtime_error(str(boost::format("TX burst (%u + %u samples) is longer than the PRT (%u samples)")
                                     % width % tail % period));
    }

    // For now, just a simple rectangular pulse or a linear frequency modulated (LFM) chirp.
    if (cfg.waveform == "rect") {
        // A plain rectangular pulse at full scale
        std::fill(pulse.begin(), pulse.begin() + width, std::complex<float>(1.0F, 0.0F));
    } else if (cfg.waveform == "lfm") {
        // A simple linear chirp from -0.5 to +0.5 rad/sample over the pulse.
        for (size_t i = 0; i < width; i++) {
            const double phase = (-0.5 + 0.5 * double(i) / width) * double(i);
            pulse[i] = std::complex<float>(std::cos(phase), std::sin(phase));
        }
    } else {
        throw std::runtime_error(str(boost::format("Unknown waveform: %s") % cfg.waveform));
    }

    std::vector<const void*> buffs(num_channels, pulse.data());

    std::atomic<bool> async_active(true);
    std::thread async_thread([&]() { tx_async_worker(tx_stream, async_active); });
    uhd::set_thread_name(&async_thread, "tx_async");

    uhd::tx_metadata_t md;
    md.start_of_burst = true;
    md.end_of_burst   = true;
    md.has_time_spec  = true;

    // send() returns once the samples are buffered, not when they are transmitted. Left
    // alone, this loop would queue pulses far into the future and a stop would only take
    // effect after they all went out. So stay at most max_lead ahead of the device.
    // Device time is mapped to host time once, here, to avoid a get_time_now() network
    // round trip per pulse.
    const auto max_lead = std::chrono::milliseconds(50);
    const auto host_at_t0 = std::chrono::steady_clock::now()
        + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>((t0 - usrp->get_time_now()).get_real_secs()));

    uint64_t k = 0;
    while (want_active) {
        const uint64_t tick = k * period; // from_ticks() takes a signed count
        const auto host_at_pulse = host_at_t0
            + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(double(tick) / rate));
        std::this_thread::sleep_until(host_at_pulse - max_lead);

        md.time_spec = t0 + uhd::time_spec_t::from_ticks(tick, rate);
        if (!cfg.tx_enable) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        const size_t sent = tx_stream->send(buffs, burst, md, 0.1);
        if (sent != burst) {
            std::cerr << boost::format("[%s] TX send timed out on pulse %u (%u of %u samples)")
                         % NOW() % k % sent % burst
                      << std::endl;
        }
        k++;
    }

    // Pulses already queued still go out. Wait past the last one so its ACKs are counted.
    std::this_thread::sleep_for(max_lead + std::chrono::milliseconds(100));
    async_active = false;
    async_thread.join();

    if (cfg.verbose) {
        std::cout << boost::format("[%s] TX sent %u pulses") % NOW() % k << std::endl;
    }
}

#pragma endregion

#pragma region RX

void transceiver::rx_worker() const
{
    const size_t period = prt_samps();

    if (cfg.verbose > 1) {
        std::cout << boost::format("[%s] Creating the RX streamer...") % NOW() << std::endl;
    }

    // Set to maximum real-time priority
    uhd::set_thread_priority_safe(1.0F, true);

    // create a receive streamer
    uhd::stream_args_t rx_stream_args("fc32", "sc16");
    rx_stream_args.channels = {0, 1};
    rx_stream_args.args = uhd::device_addr_t(cfg.args);
    uhd::rx_streamer::sptr rx_stream = usrp->get_rx_stream(rx_stream_args);
    const size_t num_channels = rx_stream->get_num_channels();
    const size_t spb = rx_stream->get_max_num_samps();
    const double rate = rx_rate();

    if (cfg.verbose) {
        std::cout << boost::format("[%s] RX rate %f Msps, PRT %u samples, %u channels, %u spb")
                     % NOW() % (1.0e-6 * rate) % period % num_channels % spb
                  << std::endl;
    }

    // Range zero. A pulse starts at the radio at t0 + k * PRT, but its leakage into the
    // receiver only shows up rx_delay later in the RX stream: the DUC filter delay,
    // the analog path, then the DDC filter delay on the way back. Both radios run on the
    // same clock, so this delay is fixed. Gate 0 is therefore counted from
    // t_rx = t0 + rx_delay instead of t0. rx_delay is rounded to whole RX samples, which
    // keeps the stream's sample times on the same grid as the gates.
    const size_t delay_samps = rx_delay_samps();
    const uhd::time_spec_t t_rx = t0 + uhd::time_spec_t::from_ticks(int64_t(delay_samps), rate);

    // 2D layout: num_channels x period, one contiguous block, channel-major.
    // Row c (channel c) starts at pulse[c * period]. Index 0 of each row is the
    // sample taken delay_samps after the burst starts, when the leakage of the pulse
    // appears (range zero).
    std::vector<std::complex<float>> pulse(num_channels * period);
    std::vector<void*> buffs(num_channels);

    // Start streaming at t_rx, so the RX sample count (tick) since t_rx tells which pulse
    // and which range gate each sample is.
    if (cfg.verbose) {
        std::cout << boost::format("[%s] RX range zero is %u samples (%.3f us) after each burst start")
                     % NOW() % delay_samps % (delay_samps / rate * 1e6)
                  << std::endl;
    }
    uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    cmd.time_spec = t_rx;
    cmd.stream_now = false;
    rx_stream->issue_stream_cmd(cmd);

    FILE* fid = fopen("data/rx_samples.bin", "wb");
    if (fid == nullptr) {
        std::cerr << boost::format("[%s] Failed to open rx_samples.bin for writing") % NOW() << std::endl;
    }
    // Only write the first N pulses to the file
    const size_t max_pulses_to_write = 20;

    uhd::rx_metadata_t md;
    size_t offset         = 0;
    size_t dropped_count  = 0;
    size_t timeout_count  = 0;
    size_t overflow_count = 0;
    bool   complete       = true;  // false if the current pulse is missing samples

    // The first samples arrive at t_rx, so the first recv() must wait at least that long
    double timeout = (t_rx - usrp->get_time_now()).get_real_secs() + 0.1;

    uint64_t k = 0;
    while (want_active) {
        // Receive straight into the pulse block, stopping at the end of the current pulse
        for (size_t c = 0; c < num_channels; c++) {
            buffs[c] = &pulse[c * period + offset];
        }
        const size_t num_samps = std::min<size_t>(spb, period - offset);

        size_t n = 0;
        try {
            n = rx_stream->recv(buffs, num_samps, md, timeout);
        } catch (const uhd::io_error& e) {
            std::cerr << "[" << NOW() << "] Caught an IO exception. " << std::endl;
            std::cerr << e.what() << std::endl;
            break;
        }
        timeout = 0.1;

        // handle error codes
        switch (md.error_code) {
            case uhd::rx_metadata_t::ERROR_CODE_NONE:
                break;
            case uhd::rx_metadata_t::ERROR_CODE_TIMEOUT:
                timeout_count++;
                continue;
            case uhd::rx_metadata_t::ERROR_CODE_OVERFLOW:
                // Samples were lost. The next packet's time stamp is used to realign.
                overflow_count++;
                complete = false;
                continue;
            default:
                std::cerr << "[" << NOW() << "] Receiver error: " << md.strerror() << std::endl;
                std::cerr << "[" << NOW() << "] Unexpected error on recv, continuing..." << std::endl;
                complete = false;
                continue;
        }
        if (n == 0) {
            continue;
        }

        // Check that these samples landed where they belong. The device time stamp of the
        // first sample gives its tick since t_rx, and tick % period is its range gate.
        if (md.has_time_spec) {
            // to_ticks() returns a signed count. RX starts streaming at t_rx, so it is
            // never negative here.
            const int64_t tick = (md.time_spec - t_rx).to_ticks(rate);
            const size_t pos = size_t(tick % period);
            if (pos != offset) {
                // Out of step (after an overflow): drop this pulse and resume at the
                // right position, so the next pulse starts cleanly at range zero.
                complete = false;
                offset = (pos + n) % period;
                if (pos + n > size_t(period)) {
                    dropped_count++; // the samples crossed into the next pulse too
                }
                if (offset == 0) {
                    dropped_count++;
                    complete = true;
                }
                continue;
            }
        }

        offset += n;
        if (offset < size_t(period)) {
            continue;
        }

        // A full pulse: pulse[c * period + i] is channel c, range gate i
        offset = 0;
        if (!complete) {
            dropped_count++;
            complete = true;
            continue;
        }
        // Write the first few pulses to a file for later analysis
        if (fid && k < max_pulses_to_write) {
            if (k == 0) {
                // write a header with the number of channels and samples per pulse
                std::cout << boost::format("[%s] Writing %u pulses (%u x %u) to rx_samples.bin")
                             % NOW() % max_pulses_to_write % num_channels % period
                          << std::endl;
                fwrite(&num_channels, sizeof(num_channels), 1, fid);
                fwrite(&period, sizeof(period), 1, fid);
            }
            if (cfg.verbose > 1) {
                std::cout << boost::format("[%s] RX pulse %u: time %.6f s")
                             % NOW() % k % md.time_spec.get_real_secs()
                          << std::endl;
            }
            fwrite(pulse.data(), sizeof(std::complex<float>), pulse.size(), fid);
            if (k + 1 == max_pulses_to_write) {
                fclose(fid);
                fid = nullptr;
            }
        }
        // TODO: hand the pulse to RadarKit here
        k++;
    }
    rx_stream->issue_stream_cmd(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);

    std::cout << boost::format("[%s] RX received %u pulses") % NOW() % k << std::endl;
    std::cout << boost::format("[%s] RX dropped_count = %u") % NOW() % dropped_count << std::endl;
    std::cout << boost::format("[%s] RX timeout_count = %u") % NOW() % timeout_count << std::endl;
    std::cout << boost::format("[%s] RX overflow_count = %u") % NOW() % overflow_count << std::endl;
}

#pragma endregion

#pragma region TRIG

// GPIO pins cannot be streamed, so there are two ways to drive a trigger from the radio:
//   ATR (automatic transmit/receive): the FPGA sets the pin from the radio's TX/RX state.
//     It goes high the moment a TX burst starts at the radio, but the RF only appears
//     after the DUC filter delay (~10.7 us at decimation 64), so an ATR trigger always
//     leads by that delay and cannot be adjusted.
//   Timed commands: the pin is in manual mode (CTRL = 0) and the host writes its OUT
//     register with set_command_time(). The radio holds each write until its clock
//     reaches that time, so the edge lands on an exact device-clock tick (8 ns at
//     125 MHz) no matter when the host sent it. This is what is being used, so the edge
//     can be placed anywhere relative to the RF.
//
// Raises the trigger trigger_lead seconds before each pulse's RF starts and lowers it when
// the RF ends. Pulse k's burst starts at the radio at t0 + k * PRT, and its RF appears
// tx_delay later (the DUC filter delay, measured on the scope).
//
// The radio's command queue is short, so this thread only stays max_lead ahead of the
// device (a few pulses), unlike tx_worker's 50 ms. It runs while want_active is set. At
// stop, tx_worker may already have queued up to ~50 ms of pulses that still go on air;
// those get no trigger.
void transceiver::trig_worker() const
{
    const size_t period = prt_samps();

    uhd::set_thread_priority_safe(1.0F, true);

    // The trigger is on bank FP0A. Only data[0] is routed to radio 0 (below), so only
    // that pin follows the timed commands. The other pins stay with the PS.
    const std::string gpio_bank = "FP0A";
    const uint32_t gpio_pins    = 0x00F;
    const std::string src       = "RF0";

    // GPIO setup. This runs inside the 1 s margin before t0, alongside the streamer setup
    // in the RX and TX threads. These writes are untimed: no command time is set yet.
    // Timed commands are executed by the radio, so the pin must be sourced from a radio.
    for (const auto& src_bank : usrp->get_gpio_src_banks()) {
        auto srcs = usrp->get_gpio_src(src_bank);
        std::cout << boost::format("[%s] GPIO %s available sources: %s")
                         % NOW() % src_bank
                         % boost::algorithm::join(usrp->get_gpio_srcs(src_bank), ", ")
                  << " -> " << src
                  << std::endl;
        srcs[0] = src;
        usrp->set_gpio_src(src_bank, srcs);
    }

    usrp->set_gpio_attr(gpio_bank, "CTRL", 0, gpio_pins);         // 0 = manual (driven by OUT)
    usrp->set_gpio_attr(gpio_bank, "DDR", gpio_pins, gpio_pins);  // 1 = output
    usrp->set_gpio_attr(gpio_bank, "OUT", 0, gpio_pins);          // start low

    std::cout << boost::format("[%s] GPIO %s data[0] driven by timed commands (CTRL=0x%03x DDR=0x%03x)")
                     % NOW() % gpio_bank % usrp->get_gpio_attr(gpio_bank, "CTRL")
                     % (usrp->get_gpio_attr(gpio_bank, "DDR") & 0xFFF)
              << std::endl;

    const double rate = tx_rate();
    const double rise = cfg.tx_delay - cfg.trigger_lead;              // after the burst start
    const double fall = cfg.tx_delay + double(pulse_samps()) / rate;  // RF end

    std::cout << boost::format("[%s] GPIO trigger %.3f us before the RF (rise %+.3f us, fall %+.3f us from burst start)")
                 % NOW() % (cfg.trigger_lead * 1e6) % (rise * 1e6) % (fall * 1e6)
              << std::endl;

    const auto to_host = [](double secs) {
        return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(secs));
    };
    const auto max_lead   = std::chrono::milliseconds(5);
    const auto host_at_t0 = std::chrono::steady_clock::now()
                            + to_host((t0 - usrp->get_time_now()).get_real_secs());

    uint64_t k = 0, late = 0;
    while (want_active) {
        const uint64_t tick     = k * period;
        const auto host_at_rise = host_at_t0 + to_host(double(tick) / rate + rise);
        std::this_thread::sleep_until(host_at_rise - max_lead);

        // A command whose time has passed still executes, but late, as soon as it arrives
        if (std::chrono::steady_clock::now() > host_at_rise) {
            late++;
        }

        // multi_usrp's command time applies to every register write that follows, from
        // any thread, so clear it right away. No other thread writes registers while
        // pulses run.
        const uhd::time_spec_t t_burst = t0 + uhd::time_spec_t::from_ticks(tick, rate);
        usrp->set_command_time(t_burst + uhd::time_spec_t(rise));
        usrp->set_gpio_attr(gpio_bank, "OUT", gpio_pins, gpio_pins);
        usrp->set_command_time(t_burst + uhd::time_spec_t(fall));
        usrp->set_gpio_attr(gpio_bank, "OUT", 0, gpio_pins);
        usrp->clear_command_time();
        k++;
    }

    // Commands execute in order, so this untimed write lands after the last falling edge
    usrp->set_gpio_attr(gpio_bank, "OUT", 0, gpio_pins);

    std::cout << boost::format("[%s] GPIO triggered %u pulses, %u late") % NOW() % k % late
              << std::endl;
}

#pragma endregion

#pragma region TUNE

// Makes the N310's RF frequency land exactly on freq below 300 MHz, for one direction.
//
// Below 300 MHz the N310 (magnesium) mixes twice: RF = AD9371 LO ("rfic") - ADF4351 LO
// ("lowband"). set_tx_freq() / set_rx_freq() put the ADF4351 at a fixed IF minus freq
// (IF = 1.95 GHz for TX, 2.4418 GHz for RX), then move the AD9371 to ADF4351 + freq.
// Both are fractional-N synthesizers with fixed steps:
//   ADF4351: PFD / 4095, where the PFD is the master clock divided down to <= 25 MHz
//            (25 MHz / 4095 = 6105 Hz at 125 MHz)
//   AD9371:  whole Hz, then rounded to a grid of 2 * master clock / 33546240 / 4
//            (1.863 Hz between 1.5 and 3 GHz)
// With the ADF4351 where UHD puts it, the AD9371 usually cannot reach ADF4351 + freq
// exactly, so RF is off by up to ~1 Hz, and by a different amount on TX and RX because
// their IFs differ. But only every fifth ADF4351 step lands on the AD9371 grid
// (6105 Hz = 3276.8 AD9371 steps). Moving the ADF4351 by up to two steps (~12 kHz, far
// inside the IF filter) onto one of those makes ADF4351 + freq a grid point, as long as
// freq itself is on the grid. Every multiple of the sample rate (1.953125 MHz) is.
//
// The LOs are set directly with set_{tx,rx}_lo_freq(), and the coerced values UHD returns
// decide which step works, so nothing here depends on the constants above being exact.
// Both LOs are shared by the two channels of the AD9371, so this retunes both channels.
// Returns the RF frequency UHD reports afterwards.
double transceiver::snap_lowband_lo(const double freq, const size_t ch, const bool tx) const
{
    const auto set_lo = [&](double f, const std::string& name) {
        return tx ? usrp->set_tx_lo_freq(f, name, ch) : usrp->set_rx_lo_freq(f, name, ch);
    };
    const auto get_lo = [&](const std::string& name) {
        return tx ? usrp->get_tx_lo_freq(name, ch) : usrp->get_rx_lo_freq(name, ch);
    };
    const auto get_rf = [&]() { return tx ? usrp->get_tx_freq(ch) : usrp->get_rx_freq(ch); };

    // At 300 MHz and up the AD9371 makes RF directly, and multiples of the sample rate
    // are already exact.
    if (freq >= 300e6) {
        return get_rf();
    }

    const double mcr  = usrp->get_master_clock_rate();
    const double pfd  = mcr / std::ceil(mcr / 25e6);
    const double step = pfd / 4095.0;
    const double k0   = std::round(get_lo("lowband") / step);

    for (int j : {0, 1, -1, 2, -2, 3, -3}) {
        const double lowband = set_lo((k0 + j) * step, "lowband");
        const double rfic    = set_lo(lowband + freq, "rfic");
        if (std::abs(rfic - lowband - freq) < 1e-4) {
            return get_rf();
        }
    }
    return get_rf(); // no exact setting found, the caller reports the residual
}

#pragma endregion

#pragma region SENSORS

// Watches the device's health sensors while the workers run. It reads them right away,
// then every cfg.sensor_interval seconds. With verbose it prints every reading. Otherwise
// it prints only warnings: the reference or an LO of channel 0 or 1 not locked, the
// motherboard temperature above cfg.temp_limit, or a failed read.
//
// UHD exposes a device's monitoring points as named "sensors":
//   get_mboard_sensor_names() / get_mboard_sensor(name)        motherboard
//   get_tx_sensor_names(ch)   / get_tx_sensor(name, ch)        TX front end
//   get_rx_sensor_names(ch)   / get_rx_sensor(name, ch)        RX front end
// Each returns a uhd::sensor_value_t (name, value, unit), read with to_bool(), to_real()
// or to_pp_string(). The names differ between devices, so look them up instead of
// assuming them. On the N310 with UHD 4.9:
//   motherboard  "ref_locked"         clock chip locked to the 10 MHz reference
//                "temp"               temperature, deg C
//                "fan"                fan speed, rpm
//                "gps_locked", "gps_time", ...
//   TX / RX      "lowband_lo_locked"  ADF4351, used below 300 MHz only
//                "ad9371_lo_locked"   AD9371
//                "lo_locked"          every LO the current frequency uses (it prints as
//                                     "all_los"; the name to look up is "lo_locked"). Use this one:
//                                     the ADF4351 reports unlocked when it is not in use
//                                     (at 300 MHz and up, or on a radio never tuned low).
void transceiver::monitor_sensors() const
{
    const auto has = [](const std::vector<std::string>& names, const std::string& name) {
        return std::find(names.begin(), names.end(), name) != names.end();
    };

    // Look up the names once: each get_*_sensor_names() is also an RPC call.
    const auto mb_names = usrp->get_mboard_sensor_names();
    const bool has_temp = has(mb_names, "temp");
    const bool has_fan  = has(mb_names, "fan");

    // Lock indicators to check: a label and a function that reads it.
    struct lock_sensor {
        std::string name;
        std::function<uhd::sensor_value_t()> read;
    };
    std::vector<lock_sensor> locks;
    if (has(mb_names, "ref_locked")) {
        locks.push_back({"mboard ref_locked", [this] { return usrp->get_mboard_sensor("ref_locked"); }});
    }
    for (size_t ch : {0, 1}) {
        if (has(usrp->get_tx_sensor_names(ch), "lo_locked")) {
            locks.push_back({str(boost::format("TX ch %u lo_locked") % ch),
                             [this, ch] { return usrp->get_tx_sensor("lo_locked", ch); }});
        }
        if (has(usrp->get_rx_sensor_names(ch), "lo_locked")) {
            locks.push_back({str(boost::format("RX ch %u lo_locked") % ch),
                             [this, ch] { return usrp->get_rx_sensor("lo_locked", ch); }});
        }
    }
    if (cfg.verbose) {
        std::cout << boost::format("[%s] Monitoring %u lock sensors%s every %.1f s")
                     % NOW() % locks.size() % (has_temp ? " and the temperature" : "")
                     % cfg.sensor_interval
                  << std::endl;
    }

    const auto interval = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(cfg.sensor_interval));
    auto next = std::chrono::steady_clock::now();
    size_t probes = 0, warnings = 0;

    while (want_active) {
        // Sleep in short steps so that stop() does not wait up to a whole interval.
        if (std::chrono::steady_clock::now() < next) {
            std::this_thread::sleep_for(100ms);
            continue;
        }
        next += interval;
        probes++;

        // A read can fail (for example if the network to MPM hiccups). Report it and try
        // again at the next interval instead of ending the thread.
        try {
            if (has_temp) {
                const double temp = usrp->get_mboard_sensor("temp").to_real();
                const double fan  = has_fan ? usrp->get_mboard_sensor("fan").to_real() : 0.0;
                if (temp > cfg.temp_limit) {
                    warnings++;
                    std::cerr << boost::format("[%s] WARNING: device temperature %.1f C is above %.1f C (fan %.0f rpm)")
                                 % NOW() % temp % cfg.temp_limit % fan
                              << std::endl;
                } else if (cfg.verbose) {
                    std::cout << boost::format("[%s] Device temperature %.1f C, fan %.0f rpm") % NOW() % temp % fan
                              << std::endl;
                }
            }
            for (const auto& s : locks) {
                const bool locked = s.read().to_bool();
                if (!locked) {
                    warnings++;
                    std::cerr << boost::format("[%s] WARNING: %s: NOT LOCKED") % NOW() % s.name << std::endl;
                } else if (cfg.verbose > 1) {
                    std::cout << boost::format("[%s] %s: locked") % NOW() % s.name << std::endl;
                }
            }
        } catch (const std::exception& e) {
            warnings++;
            std::cerr << boost::format("[%s] WARNING: sensor read failed: %s") % NOW() % e.what() << std::endl;
        }
    }

    std::cout << boost::format("[%s] Sensors probed %u times, %u warnings") % NOW() % probes % warnings << std::endl;
}

#pragma endregion

#pragma region SETUP

// Opens the device. The clock and time source are set here, once: they do not depend on
// the radar parameters, and changing the clock source makes the N310 resynchronize its
// clocks, which is best done before anything is tuned.
transceiver::transceiver(const radar_config& config) : cfg(config)
{
    usrp = uhd::usrp::multi_usrp::make(cfg.args);

    // Show details of the device and its daughterboards.
    if (config.verbose > 1) {
        std::cout << boost::format("Using Device: %s") % usrp->get_pp_string() << std::endl;
    }

    // Shared time base. TX and RX run on the same device clock, so starting both at t0
    // puts the first pulse at RX sample 0. For an external 10 MHz / PPS reference, use
    // set_clock_source("external"), set_time_source("external") and set_time_next_pps().
    usrp->set_clock_source("internal");
    usrp->set_time_source("internal");
    if (config.verbose) {
        std::cout << boost::format("[%s] Setting device timestamp to 0...") % NOW() << std::endl;
    }
    usrp->set_time_now(uhd::time_spec_t(0.0));
}

transceiver::~transceiver()
{
    stop();
}

// Applies cfg to the device: sample rates, antennas, tuning and gains. Call it before
// start(), and again after the configuration changes (reconfigure() does this).
void transceiver::setup()
{
    if (!threads.empty()) {
        throw std::logic_error("transceiver: stop() before setup()");
    }

    // get clock frequency and print it
    const double clock_rate = usrp->get_master_clock_rate();
    std::cout << boost::format("[%s] Master clock rate: %.3f MHz") % NOW() % (clock_rate / 1e6) << std::endl;

    usrp->set_rx_rate(clock_rate / double(cfg.rx_decimation));
    usrp->set_tx_rate(clock_rate / double(cfg.tx_decimation));

    // Read back the rates actually set, after coercion. From here on, the derived values
    // (prt_samps(), tune_freq(), ...) are valid.
    tx_rate_ = usrp->get_tx_rate();
    rx_rate_ = usrp->get_rx_rate();

    const double rate      = tx_rate();
    const double best_freq = tune_freq();
    std::cout << boost::format("[%s] Center frequency %.6f MHz -> %.6f MHz (%d x %.6f Msps)")
                 % NOW() % (cfg.freq / 1e6) % (best_freq / 1e6) % int(std::lround(best_freq / rate))
                 % (rate / 1e6)
              << std::endl;

    // A tune request is split between the analog LOs and a digital NCO (the "DSP" shift in
    // the FPGA's DUC/DDC). By default UHD puts any part the LO synthesizer cannot hit into
    // the NCO. Here the NCO is pinned to 0 Hz so only the RF LOs move the signal. They run
    // continuously, phase locked to the reference that also clocks the sample rate. The
    // NCO's phase across the idle gaps between bursts is not documented, so it is left out.
    uhd::tune_request_t tune_req(best_freq);
    tune_req.dsp_freq_policy = uhd::tune_request_t::POLICY_MANUAL;
    tune_req.dsp_freq        = 0.0;

    const size_t period = prt_samps();

    // RF front end. On the N310, TX/RX is the only transmit port. Receiving on RX2 keeps
    // the receiver off the TX/RX switch. Each AD9371 shares its LO across its channel
    // pair, so channels 0 and 1 are tuned together.
    for (size_t ch : {0, 1}) {
        // Setup the antenna ports.
        usrp->set_tx_antenna("TX/RX", ch);
        usrp->set_rx_antenna("RX2", ch);

        // Tune. Even below 300 MHz, where snap_lowband_lo() then moves the LOs, this is
        // needed: it selects the band (lowband or highband mixing path, RF switches and
        // filter banks) and sets the DSP shift to 0. snap_lowband_lo() only moves the two
        // LO frequencies.
        usrp->set_tx_freq(tune_req, ch);
        usrp->set_rx_freq(tune_req, ch);

        // Below 300 MHz, set_*_freq() leaves the RF up to ~1 Hz off, differently on TX and
        // RX. Move the LOs so both land exactly on best_freq (see snap_lowband_lo). The DSP
        // shift is still 0, so the RF frequencies are the actual frequencies.
        const double tx_actual = snap_lowband_lo(best_freq, ch, true);
        const double rx_actual = snap_lowband_lo(best_freq, ch, false);
        if (cfg.verbose > 1) {
            std::cout << boost::format("[%s] ch %u LOs: TX rfic %.6f - lowband %.6f Hz, RX rfic %.6f - lowband %.6f Hz")
                         % NOW() % ch % usrp->get_tx_lo_freq("rfic", ch) % usrp->get_tx_lo_freq("lowband", ch)
                         % usrp->get_rx_lo_freq("rfic", ch) % usrp->get_rx_lo_freq("lowband", ch)
                      << std::endl;
        }

        // The synthesizer may land slightly off the requested frequency. Any error
        // accumulates: pulse k is off by k * (error * period / rate) cycles.
        const double cycles   = tx_actual * double(period) / rate;
        const double step_deg = 360.0 * (cycles - std::round(cycles));
        std::cout << boost::format("[%s] TX ch %u actual %.6f Hz, phase step %.3g deg/pulse (%.3g deg/s)")
                     % NOW() % ch % tx_actual % step_deg % (step_deg * cfg.prf)
                  << std::endl;

        // For the echoes, what matters is that the RX LO matches the TX LO exactly. Then
        // the TX phase cancels on receive and a stationary target has a constant phase.
        // Compare with a tolerance: each value is a difference of two ~2 GHz doubles
        if (std::abs(rx_actual - tx_actual) > 1e-3) {
            std::cerr << boost::format("[%s] WARNING: ch %u RX %.6f Hz != TX %.6f Hz, echo phase drifts %.3g deg/pulse")
                         % NOW() % ch % rx_actual % tx_actual
                         % (360.0 * (rx_actual - tx_actual) * double(period) / rate)
                      << std::endl;
        }

        // TX amplifier. The N310 front end (Magnesium) has no separate "amp on" call. The
        // amp is one of the gain stages, next to the AD9371 attenuator ("rfic") and the
        // DSA ("dsa"). Its supply and enable bits are always on (the driver leaves them on
        // in both ATR states for faster settling). What changes is an RF switch that routes
        // the signal through the amp and the TX filter bank, or around both through a
        // bypass path. The gain profile decides how that switch is set:
        //   "default"                             gain table: amp bypassed below 40 dB of
        //                                         TX gain, in the path from 40 dB up
        //   "default_rf_filter_bypass_always_off" same gain table, but the amp (and the
        //                                         filter bank) are always in the path
        //   "default_rf_filter_bypass_always_on"  amp always bypassed
        //   "manual"                              set "rfic", "dsa" and "amp" (0 or 10 dB)
        //                                         one by one with set_tx_gain(g, name, ch)
        // The driver reads the profile of channel 0 for the whole radio, and it uses the
        // profile only when the gain or frequency is set next. So set it on both channels,
        // before set_tx_gain().
        usrp->set_tx_gain_profile(cfg.tx_amp ? "default_rf_filter_bypass_always_off" : "default", ch);
        usrp->set_tx_gain(cfg.tx_gain, ch);

        // A radar needs a fixed RX gain so echo amplitudes can be compared. The AD9371 has
        // an AGC, but the N310 driver (magnesium) never enables it and does not implement
        // set_rx_agc() (it throws). The gain set here is what the receiver uses.
        usrp->set_rx_gain(cfg.rx_gain, ch);

        // The gain actually set, after UHD rounds it to the steps the stages can do
        if (cfg.verbose) {
            std::cout << boost::format("[%s] RX ch %u: %.6f MHz, %.1f dB (range %.1f to %.1f dB)")
                        % NOW() % ch % (usrp->get_rx_freq(ch) / 1e6) % usrp->get_rx_gain(ch)
                        % usrp->get_rx_gain_range(ch).start() % usrp->get_rx_gain_range(ch).stop()
                    << std::endl;
            std::cout << boost::format("[%s] TX ch %u: %.6f MHz, %.1f dB, gain profile %s")
                         % NOW() % ch % (usrp->get_tx_freq(ch) / 1e6) % usrp->get_tx_gain(ch)
                         % usrp->get_tx_gain_profile(ch)
                      << std::endl;
        }
    }
}

// Picks t0 and starts the RX, TX and trigger workers.
void transceiver::start()
{
    if (!threads.empty()) {
        throw std::logic_error("transceiver: already started");
    }
    tx_rate(); // throws if setup() was not called

    // Leave enough margin for the threads to set up before t0: RX and TX create their
    // streamers, and trig_worker configures the GPIO.
    t0 = usrp->get_time_now() + uhd::time_spec_t(0.2);
    std::cout << boost::format("[%s] TX/RX start at device time %.6f s") % NOW() % t0.get_real_secs() << std::endl;

    want_active = true;

    if (cfg.verbose > 1) {
        std::cout << boost::format("[%s] Spawning worker threads...") % NOW() << std::endl;
    }

    // spawn a thread to handle the RX stream
    threads.emplace_back([this]() { rx_worker(); });
    uhd::set_thread_name(&threads.back(), "rx_worker");

    // spawn a thread to handle the TX pulses
    threads.emplace_back([this]() { tx_worker(); });
    uhd::set_thread_name(&threads.back(), "tx_worker");

    // spawn a thread to drive the GPIO trigger with timed commands
    threads.emplace_back([this]() { trig_worker(); });
    uhd::set_thread_name(&threads.back(), "trig_worker");

    // spawn a thread to watch the device's health sensors
    threads.emplace_back([this]() { monitor_sensors(); });
    uhd::set_thread_name(&threads.back(), "monitor");
}

// Stops the workers and waits for them. Each one prints its counters as it exits.
// Safe to call when nothing is running.
void transceiver::stop()
{
    want_active = false;
    for (auto& t : threads) {
        t.join();
    }
    threads.clear();
}

// Stops, applies a new configuration and starts again. The device stays open, and its
// clock keeps running, so only t0 is new.
void transceiver::reconfigure(const radar_config& config)
{
    stop();
    cfg = config;
    setup();
    start();
}

#pragma endregion

#pragma region MAIN

// main
int UHD_SAFE_MAIN(int argc, char* argv[])
{
    const std::string help_text =
    "usage: trxd [OPTIONS]\n"
    "  This program is transceiver relay to the USRP device.\n";

    // The radar parameters, with their hard-coded defaults (see radar_config)
    radar_config cfg;

    // get environmental variable for USRP device args
    const char* env_args = std::getenv("UHD_CUSTOM_ENV_ARGS");
    if (env_args) {
        cfg.args = std::string(env_args);
    }

    double duration = 42.0;

    // setup the program options
    po::options_description desc("options");
    desc.add_options()
        ("help", "Show this help message and exit.")
        ("verbose", po::value<int>(&cfg.verbose)->default_value(0), "Verbose output (0-2).")
        ("args", po::value<std::string>(&cfg.args)->default_value(cfg.args), "USRP device args.")
        ("duration", po::value<double>(&duration)->default_value(42.0), "Duration of the test in seconds.")
        ("no-tx", "Do not transmit: run RX and the trigger only.")
    ;
    // clang-format on
    po::variables_map vm;
    po::store(po::parse_command_line(argc, argv, desc), vm);
    po::notify(vm);

    // print the help message
    if (vm.count("help")) {
        std::cout << help_text << std::endl;
        std::cout << desc << std::endl;
        return EXIT_SUCCESS;
    }
    cfg.tx_enable = !vm.count("no-tx");

    transceiver trx(cfg);
    trx.setup();
    trx.start();

    std::this_thread::sleep_for(std::chrono::duration<double>(duration));

    trx.stop();

    // finished
    std::cout << std::endl << "Done!" << std::endl << std::endl;

    return EXIT_SUCCESS;
}
