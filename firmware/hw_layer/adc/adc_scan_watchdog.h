#pragma once

#include <cstdint>

// The background slow ADC scan restarts itself from its own end callback: a single overrun
// or DMA error ends it for good, while the sample buffer keeps its last values. Published as
// new, those values would hide the failure from every sensor timeout, pedal and throttle
// included. [tag:frozen_slow_adc]
class AdcScanWatchdog {
public:
	// A complete scan takes about 1 ms, sensor timeouts start at 10 ms
	static constexpr efidur_t LIMIT = MS2NT(5);

	enum class Result {
		Fresh,
		Stale,
		Restart,	// stale for one more LIMIT: time to start the scan again
	};

	// completedScans: any counter that moves with each complete scan
	Result check(uint32_t completedScans, efitick_t nowNt) {
		if (!m_started || completedScans != m_lastScans) {
			m_started = true;
			m_lastScans = completedScans;
			m_lastProgress = nowNt;
			m_lastRestart = nowNt;
			return Result::Fresh;
		}

		if (nowNt - m_lastProgress < LIMIT) {
			return Result::Fresh;
		}

		if (nowNt - m_lastRestart < LIMIT) {
			return Result::Stale;
		}

		m_lastRestart = nowNt;
		return Result::Restart;
	}

private:
	bool m_started = false;
	uint32_t m_lastScans = 0;
	efitick_t m_lastProgress = 0;
	efitick_t m_lastRestart = 0;
};
