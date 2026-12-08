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
#include <cmath>
#include <complex>
#include <cstdlib>
#include <iostream>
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
    const auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(
        delta - hours - minutes - seconds);

    return str(boost::format("%02d:%02d:%02d.%06d") % hours.count() % minutes.count()
               % seconds.count() % nanoseconds.count());
}

#define NOW() (time_delta_str(start_time))

#pragma region RX

void rx_worker(uhd::usrp::multi_usrp::sptr usrp,
    const std::string args,
    const start_time_type& start_time,
    const uhd::time_spec_t t0,
    const double prt,
    const double pulse_width,
    std::atomic<bool>& want_active)
{
    std::cout << boost::format("[%s] Creating the RX streamer...") % NOW() << std::endl;

    // Set to maximum real-time priority
    uhd::set_thread_priority_safe(1.0F, true);

    // create a receive streamer
    uhd::stream_args_t rx_stream_args("fc32", "sc16");
    rx_stream_args.channels = {0, 1};
    rx_stream_args.args = uhd::device_addr_t(args);
    uhd::rx_streamer::sptr rx_stream = usrp->get_rx_stream(rx_stream_args);

    const double rate         = usrp->get_rx_rate();
    const size_t num_channels = rx_stream->get_num_channels();
    const size_t spb          = rx_stream->get_max_num_samps();

    // Same integer sample math as tx_worker, so RX pulse boundaries match TX pulses exactly
    const size_t prt_samps   = size_t(std::llround(prt * rate));
    const size_t pulse_samps = std::max<size_t>(1, size_t(std::llround(pulse_width * rate)));
    // TODO: use pulse_samps to determine the blind range

    std::cout << boost::format("[%s] RX rate %f Msps, PRT %u samples, pulse %u samples, %u channels, %u samples per buffer")
                 % NOW() % (1.0e-6 * rate) % prt_samps % pulse_samps % num_channels % spb
              << std::endl;

    // 2D layout: num_channels x prt_samps, one contiguous block, channel-major.
    // Row c (channel c) starts at pulse[c * prt_samps]. Index 0 of each row is the
    // sample taken at the moment the pulse leaves the antenna (range zero).
    std::vector<std::complex<float>> pulse(num_channels * prt_samps);
    std::vector<void*> buffs(num_channels);

    // Start streaming at t0, the device time of the first TX pulse, so the RX sample
    // count (tick) since t0 tells which pulse and which range gate each sample is.
    uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    cmd.time_spec  = t0;
    cmd.stream_now = false;
    rx_stream->issue_stream_cmd(cmd);

    FILE* fid = fopen("rx_samples.bin", "wb");
    if (fid == nullptr) {
        std::cerr << boost::format("[%s] Failed to open rx_samples.bin for writing") % NOW() << std::endl;
    }
    const size_t max_pulses_to_write = 10; // Only write the first 10 pulses to the file

    uhd::rx_metadata_t md;
    size_t offset         = 0;     // next sample position within the current pulse (column)
    bool   complete       = true;  // false if the current pulse is missing samples
    size_t pulse_count    = 0;     // complete pulses received
    size_t dropped_count  = 0;     // pulses discarded because samples were lost
    size_t timeout_count  = 0;
    size_t overflow_count = 0;
    unsigned long long num_rx_samps = 0;

    // The first samples arrive at t0, so the first recv() must wait at least that long
    double timeout = (t0 - usrp->get_time_now()).get_real_secs() + 0.1;

    while (want_active) {
        // Receive straight into the pulse block, stopping at the end of the current pulse
        for (size_t c = 0; c < num_channels; c++) {
            buffs[c] = &pulse[c * prt_samps + offset];
        }
        const size_t num_samps = std::min(spb, prt_samps - offset);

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
        num_rx_samps += n;

        // Check that these samples landed where they belong. The device time stamp of the
        // first sample gives its tick since t0, and tick % prt_samps is its range gate.
        if (md.has_time_spec) {
            const long long tick = (md.time_spec - t0).to_ticks(rate);
            const size_t    pos  = size_t(tick % (long long)prt_samps);
            if (pos != offset) {
                // Out of step (after an overflow): drop this pulse and resume at the
                // right position, so the next pulse starts cleanly at range zero.
                complete = false;
                offset   = (pos + n) % prt_samps;
                if (pos + n > prt_samps) {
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
        if (offset < prt_samps) {
            continue;
        }

        // A full pulse: pulse[c * prt_samps + i] is channel c, range gate i
        offset = 0;
        if (!complete) {
            dropped_count++;
            complete = true;
            continue;
        }
        if (fid && pulse_count < max_pulses_to_write) {
            fwrite(pulse.data(), sizeof(std::complex<float>), pulse.size(), fid);
            std::cout << boost::format("[%s] Wrote pulse %u (%u x %u) to rx_samples.bin")
                         % NOW() % pulse_count % num_channels % prt_samps
                      << std::endl;
            if (pulse_count + 1 == max_pulses_to_write) {
                fclose(fid);
                fid = nullptr;
            }
        }
        // TODO: hand the pulse to RadarKit here
        pulse_count++;
    }
    rx_stream->issue_stream_cmd(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
    if (fid) {
        fclose(fid);
    }

    std::cout << boost::format("[%s] RX received %u pulses") % NOW() % pulse_count << std::endl;
    std::cout << boost::format("[%s] RX dropped_count = %u") % NOW() % dropped_count << std::endl;
    std::cout << boost::format("[%s] RX timeout_count = %u") % NOW() % timeout_count << std::endl;
    std::cout << boost::format("[%s] RX overflow_count = %u") % NOW() % overflow_count << std::endl;
    std::cout << boost::format("[%s] RX received %llu samples per channel") % NOW() % num_rx_samps << std::endl;
}

#pragma endregion

#pragma region TX_MSG

// TX errors are not returned by send(). The device reports them asynchronously, so a
// separate loop reads them with recv_async_msg(). Each channel reports separately.
void tx_async_worker(uhd::tx_streamer::sptr tx_stream,
    const start_time_type& start_time,
    std::atomic<bool>& want_active)
{
    size_t ack_count = 0;
    size_t underflow_count = 0;
    size_t seq_error_count = 0;
    size_t late_count = 0;
    size_t other_count = 0;

    uhd::async_metadata_t amd;
    while (want_active) {
        if (!tx_stream->recv_async_msg(amd, 0.1)) {
            continue; // timed out, nothing to report
        }
        switch (amd.event_code) {
            case uhd::async_metadata_t::EVENT_CODE_BURST_ACK:
                ack_count++; // a burst (one pulse) finished on this channel
                break;
            case uhd::async_metadata_t::EVENT_CODE_UNDERFLOW:
            case uhd::async_metadata_t::EVENT_CODE_UNDERFLOW_IN_PACKET:
                underflow_count++; // ran out of samples in the middle of a burst
                break;
            case uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR:
            case uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR_IN_BURST:
                seq_error_count++; // a packet was lost between host and device
                break;
            case uhd::async_metadata_t::EVENT_CODE_TIME_ERROR:
                late_count++; // a burst arrived after its time_spec had passed
                if (late_count <= 5) {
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

    std::cout << boost::format("[%s] TX burst ACKs = %u (one per channel per pulse)") % NOW() % ack_count << std::endl;
    std::cout << boost::format("[%s] TX underflow_count = %u") % NOW() % underflow_count << std::endl;
    std::cout << boost::format("[%s] TX seq_error_count = %u") % NOW() % seq_error_count << std::endl;
    std::cout << boost::format("[%s] TX late_count = %u") % NOW() % late_count << std::endl;
    if (other_count) {
        std::cout << boost::format("[%s] TX other events = %u") % NOW() % other_count << std::endl;
    }
}

#pragma endregion

#pragma region TX

// Sends one timed burst per pulse: pulse k leaves the antenna at device time
// t0 + k * PRT. With end_of_burst set on every pulse, the radio outputs zeros between
// pulses, so the gaps are not underflows.
void tx_worker(uhd::usrp::multi_usrp::sptr usrp,
    const std::string args,
    const start_time_type& start_time,
    const uhd::time_spec_t t0,
    const double prt,
    const double pulse_width,
    std::atomic<bool>& want_active)
{
    std::cout << boost::format("[%s] Creating the TX streamer...") % NOW() << std::endl;

    uhd::set_thread_priority_safe(1.0F, true);

    uhd::stream_args_t tx_stream_args("fc32", "sc16");
    tx_stream_args.channels = {0, 1};
    tx_stream_args.args = uhd::device_addr_t(args);
    uhd::tx_streamer::sptr tx_stream = usrp->get_tx_stream(tx_stream_args);
    const size_t num_channels = tx_stream->get_num_channels();

    // Work in whole samples so pulse timing never drifts. Integer ticks are exact,
    // while k * prt in floating point accumulates error over a long run.
    const double rate = usrp->get_tx_rate();
    const long long prt_samps = std::llround(prt * rate);
    const size_t pulse_samps = std::max<size_t>(1, size_t(std::llfloor(pulse_width * rate)));

    std::cout << boost::format("[%s] TX rate %f Msps, PRT %lld samples (%.3f us), pulse %u samples (%.3f us) on %u channels")
                 % NOW() % (rate / 1e6) % prt_samps % (prt_samps / rate * 1e6)
                 % pulse_samps % (pulse_samps / rate * 1e6) % num_channels
              << std::endl;

    // A plain rectangular pulse at 80% scale. Swap in a shaped or coded waveform later.
    std::vector<std::complex<float>> pulse(pulse_samps, {0.8F, 0.0F});
    std::vector<const void*> buffs(num_channels, pulse.data()); // same waveform on each channel

    std::atomic<bool> async_active(true);
    std::thread async_thread([&]() { tx_async_worker(tx_stream, start_time, async_active); });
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

    long long k = 0;
    while (want_active) {
        const long long tick = k * prt_samps;
        const auto host_at_pulse = host_at_t0
            + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(double(tick) / rate));
        std::this_thread::sleep_until(host_at_pulse - max_lead);

        md.time_spec = t0 + uhd::time_spec_t::from_ticks(tick, rate);
        const size_t sent = tx_stream->send(buffs, pulse_samps, md, 1.0);
        if (sent != pulse_samps) {
            std::cerr << boost::format("[%s] TX send timed out on pulse %lld (%u of %u samples)")
                         % NOW() % k % sent % pulse_samps
                      << std::endl;
        }
        k++;
    }

    // Pulses already queued still go out. Wait past the last one so its ACKs are counted.
    std::this_thread::sleep_for(max_lead + std::chrono::milliseconds(100));
    async_active = false;
    async_thread.join();

    std::cout << boost::format("[%s] TX sent %lld pulses") % NOW() % k << std::endl;
}

#pragma endregion

#pragma region GPIO

// GPIO pins cannot be streamed. Instead, the pin is put in ATR (automatic transmit/receive)
// mode: the FPGA drives it from the radio's state, so it goes high on exactly the clock
// cycles a TX burst is on air, with no host involvement.
//
// The radio has four ATR states, each with its own output value:
//   ATR_0X  idle (neither TX nor RX)
//   ATR_RX  receive only      -> between pulses (RX streams continuously)
//   ATR_TX  transmit only
//   ATR_XX  full duplex       -> during a pulse (TX burst while RX streams)
void setup_gpio(uhd::usrp::multi_usrp::sptr usrp, const start_time_type& start_time)
{
    const std::string bank = "FP0A";
    const uint32_t pin     = 1u << 0;

    // On the N310, each front-panel pin can be driven by the PS (ARM processor) or by
    // one of the radios. Route data[0] to radio 0, whose ATR follows channels 0 and 1.
    // Pin sources are listed per connector ("FP0"), not per radio ("FP0A").
    for (const auto& src_bank : usrp->get_gpio_src_banks()) {
        auto srcs = usrp->get_gpio_src(src_bank);
        std::cout << boost::format("[%s] GPIO %s available sources: %s")
                         % NOW() % src_bank
                         % boost::algorithm::join(usrp->get_gpio_srcs(src_bank), ", ")
                  << std::endl;
        srcs[0] = "RF0";
        usrp->set_gpio_src(src_bank, srcs);
    }

    usrp->set_gpio_attr(bank, "CTRL", pin, 0xFFF); // All driven by the ATR logic
    usrp->set_gpio_attr(bank, "DDR", pin, pin);    // 1 = output
    usrp->set_gpio_attr(bank, "ATR_0X", 0, pin);   // idle: low
    usrp->set_gpio_attr(bank, "ATR_RX", 0, pin);   // RX only (between pulses): low
    usrp->set_gpio_attr(bank, "ATR_TX", pin, pin); // TX only: high
    usrp->set_gpio_attr(bank, "ATR_XX", pin, pin); // TX + RX (during a pulse): high

    std::cout << boost::format("[%s] GPIO %s data[0] follows TX bursts (CTRL=0x%03x DDR=0x%03x)")
                     % NOW() % bank % usrp->get_gpio_attr(bank, "CTRL")
                     % usrp->get_gpio_attr(bank, "DDR")
              << std::endl;
}

#pragma endregion

#pragma region MAIN

// main
int UHD_SAFE_MAIN(int argc, char* argv[])
{
    const std::string help_text =
    "usage: trxd [OPTIONS]\n"
    "  This program is transceiver relay to the USRP device. More to come ...\n";

    // hard-coded for now, will replace with RadarKit's preference derived configurations
    std::string args = "type:n3xx,addr=192.168.10.2,master_clock_rate=125e6";

    // get environmental variable for USRP device args
    const char* env_args = std::getenv("UHD_CUSTOM_ENV_ARGS");
    if (env_args) {
        std::cout << "Using USRP device args from UHD_CUSTOM_ENV_ARGS: " << env_args << std::endl;
        args = std::string(env_args);
    } else {
        std::cout << "Using default USRP device args: " << args << std::endl;
    }

    std::string rx_subdev, tx_subdev;
    std::string rx_otw = "sc16";
    std::string tx_otw = "sc16";

    int verbose = 0;

    const int rx_decimation = 64;
    const int tx_decimation = 64;

    double freq = 10e6;
    double prt = 1.0e-3;
    double tx_gain = 0.0;
    double pulse_width = 50.0e-6;
    double duration = 42.0;

    // setup the program options
    po::options_description desc("options");
    desc.add_options()
        ("help", "Show this help message and exit.")
        ("verbose", po::value<int>(&verbose)->default_value(0), "Verbose output (0-2).")
        ("args", po::value<std::string>(&args)->default_value(args), "USRP device args.")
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

    std::cout << std::endl;
    uhd::usrp::multi_usrp::sptr usrp = uhd::usrp::multi_usrp::make(args);

    start_time_type start_time(std::chrono::steady_clock::now());
    std::cout << boost::format("[%s] Creating the usrp device with: %s...") % NOW() % args << std::endl;

    if (verbose) {
        std::cout << boost::format("Using Device: %s") % usrp->get_pp_string() << std::endl;
        std::cout << boost::format("[%s] Setting device timestamp to 0...") % NOW() << std::endl;
    }

    // int num_mboards = usrp->get_num_mboards();
    // get clock frequency and print it
    double clock_rate = usrp->get_master_clock_rate();
    std::cout << boost::format("[%s] Master clock rate: %.3f MHz") % NOW() % (clock_rate / 1e6) << std::endl;

    std::atomic<bool> want_active(true);
    std::vector<std::thread> threads;

    // hard-coded for now, will replace with RadarKit's preference derived configurations
    double rx_rate = clock_rate / (double)rx_decimation;
    double tx_rate = clock_rate / (double)tx_decimation;

    usrp->set_rx_rate(rx_rate);
    usrp->set_tx_rate(tx_rate);

    // RF front end. On the N310, TX/RX is the only transmit port. Receiving on RX2 keeps
    // the receiver off the TX/RX switch. Each AD9371 shares its LO across its channel
    // pair, so channels 0 and 1 are tuned together.
    for (size_t ch : {0, 1}) {
        usrp->set_tx_freq(uhd::tune_request_t(freq), ch);
        usrp->set_rx_freq(uhd::tune_request_t(freq), ch);
        usrp->set_tx_gain(tx_gain, ch);
        usrp->set_tx_antenna("TX/RX", ch);
        usrp->set_rx_antenna("RX2", ch);
    }
    for (size_t ch : {0, 1}) {
        const auto names = usrp->get_tx_sensor_names(ch);
        if (std::find(names.begin(), names.end(), "lo_locked") != names.end()) {
            const bool locked = usrp->get_tx_sensor("lo_locked", ch).to_bool();
            std::cout << boost::format("[%s] TX ch %u: %.3f MHz, %.1f dB, LO %s")
                         % NOW() % ch % (usrp->get_tx_freq(ch) / 1e6) % usrp->get_tx_gain(ch)
                         % (locked ? "locked" : "NOT LOCKED")
                      << std::endl;
        }
    }

    setup_gpio(usrp, start_time);

    // Shared time base. TX and RX run on the same device clock, so starting both at t0
    // puts the first pulse at RX sample 0. For an external 10 MHz / PPS reference, use
    // set_clock_source("external"), set_time_source("external") and set_time_next_pps().
    usrp->set_clock_source("internal");
    usrp->set_time_source("internal");
    usrp->set_time_now(uhd::time_spec_t(0.0));

    // Leave enough margin for both threads to create their streamers before t0.
    const uhd::time_spec_t t0 = usrp->get_time_now() + uhd::time_spec_t(1.0);
    std::cout << boost::format("[%s] TX/RX start at device time %.6f s") % NOW() % t0.get_real_secs() << std::endl;

    // spawn a thread to handle the RX stream
    threads.emplace_back([=, &want_active]() {
        rx_worker(usrp, args, start_time, t0, prt, pulse_width, want_active);
    });
    uhd::set_thread_name(&threads.back(), "rx_worker");

    // spawn a thread to handle the TX pulses
    threads.emplace_back([=, &want_active]() {
        tx_worker(usrp, args, start_time, t0, prt, pulse_width, want_active);
    });
    uhd::set_thread_name(&threads.back(), "tx_worker");

    const int64_t secs  = int64_t(duration);
    const int64_t usecs = int64_t((duration - double(secs)) * 1e6);

    std::chrono::microseconds sleep_duration = std::chrono::seconds(secs) + std::chrono::microseconds(usecs);
    // std::cout << "sleep_duration.count() = " << sleep_duration.count() << std::endl;

    // sleep for duration seconds, then set the want_active flag to false
    std::this_thread::sleep_for(sleep_duration);

    want_active = false;
    for (auto& t : threads) {
        t.join();
    }

    // finished
    std::cout << std::endl << "Done!" << std::endl << std::endl;

    return EXIT_SUCCESS;
}
