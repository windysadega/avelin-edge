# Avelin Edge — Real-Time Edge Sensing for QNX SDP 8.0

**QNX Global Hackathon** · Category: **Robotics & Medical**
(real-time applications where timing, safety, or reliability is critical)

Avelin Edge is a safety-oriented sensor-fusion monitor written in portable
POSIX C for the **QNX Neutrino RTOS (QNX SDP 8.0)**. It samples an IMU +
thermal sensor feed at 100 Hz, fuses the channels with EWMA filters, and
raises an alert the moment any channel deviates abnormally (z-score > 3.5) —
impact spikes, gyro runaway, thermal excursions — while continuously
proving its own timing: deadline misses, worst-case jitter, and dropped
samples are measured and reported every run.

## Why QNX

Medical robots, surgical arms, and mobile care robots cannot tolerate a
general-purpose OS deciding *when* a safety check runs. QNX's microkernel
and fixed-priority preemptive scheduling give Avelin Edge deterministic
sampling: the sampler thread runs at SCHED_FIFO priority 30, the fusion /
anomaly thread at priority 20, so sensing always preempts analysis, and
analysis always preempts logging. On QNX the sampler is driven by a native
**Neutrino pulse timer** (`ChannelCreate` + `SIGEV_PULSE_INIT` +
`MsgReceivePulse`), the idiomatic QNX way to build periodic real-time work.

## Architecture

```
[IMU + thermal] --100 Hz--> sampler thread (SCHED_FIFO 30, QNX pulse timer)
                              |  lock-free SPSC ring buffer (256 samples)
                              v
                            fusion thread (SCHED_FIFO 20)
                              EWMA fusion per channel -> z-score anomaly
                              detector -> [ALERT] + timing watchdog stats
```

- **Lock-free SPSC ring buffer** — the sampler never blocks on the consumer;
  overflow is counted, never silent.
- **EWMA fusion + z-score detection** — each sample is scored *before* it is
  absorbed into the statistics, so a spike cannot hide inside its own mean.
- **Timing watchdog** — per-sample jitter vs. the 10 ms period, deadline
  misses, max jitter, dropped count: the run summary is the safety evidence.

## Build & run

### QNX SDP 8.0 (target: aarch64le / x86_64, hardware or QEMU)

Requires the free non-commercial QNX SDP 8.0 from QNX Everywhere.

```sh
source ~/qnx800/qnxsdp-env.sh        # puts qcc on PATH
make qnx QNX_TARGET=aarch64le        # or QNX_TARGET=x86_64
# deploy avelin_edge_qnx to the target / QEMU image, then:
./avelin_edge_qnx 8
```

CMake is also provided (`CMakeLists.txt`) for use with the QNX toolchain.

### Host simulation (Linux, development / CI)

The identical source builds on Linux; the sensor feed is simulated
(smooth motion + noise + three injected faults) so the full pipeline can
be exercised without hardware:

```sh
make
./avelin_edge 8
```

## Verified host run (real output, `docs/host-run-output.txt`)

```
[ALERT] seq=300 t=3.00s accel=15.81 (z=66.7)   <- injected impact spike
[ALERT] seq=520 t=5.20s gyro=55.9  (z=81.8)    <- injected gyro runaway
[ALERT] seq=650 t=6.50s temp=44.6  (z=6509)    <- injected thermal spike
produced 800 / consumed 800 / dropped 0 / deadline misses 0
result: PASS — faults detected, no samples lost
```

## Honest status

- The code is **compiled and run on a Linux host** as a simulation of the
  sensor feed (output above). SCHED_FIFO priorities are requested but an
  unprivileged Linux host refuses them; on QNX they are granted.
- The QNX-specific path (`__QNX__`: Neutrino channel + pulse timer) is in
  the same source file and builds with `qcc` from QNX SDP 8.0; it has
  **not yet been executed on QNX hardware/QEMU** in this submission —
  that is the first "What's next" item, and the build instructions above
  are exactly how to reproduce it.
- `read_sensors()` is the single hardware seam: replace the simulated
  feed with real IMU/thermal driver reads and nothing else changes.

## License

MIT — see `LICENSE`.
