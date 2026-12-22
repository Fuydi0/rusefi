#include "pch.h"
#include "adc_scan_watchdog.h"

using Result = AdcScanWatchdog::Result;

TEST(AdcScanWatchdog, RunningScanStaysFresh) {
	AdcScanWatchdog dut;
	efitick_t now = MS2NT(100);
	for (uint32_t scans = 0; scans < 1000; scans++) {
		EXPECT_EQ(Result::Fresh, dut.check(scans, now));
		now += MS2NT(1);
	}
}

TEST(AdcScanWatchdog, FirstScanMayTakeSomeTime) {
	AdcScanWatchdog dut;
	EXPECT_EQ(Result::Fresh, dut.check(0, MS2NT(100)));
	EXPECT_EQ(Result::Fresh, dut.check(0, MS2NT(104)));
	EXPECT_EQ(Result::Fresh, dut.check(1, MS2NT(105)));
}

TEST(AdcScanWatchdog, StoppedScanIsReportedAndRestarted) {
	AdcScanWatchdog dut;
	EXPECT_EQ(Result::Fresh, dut.check(7, MS2NT(100)));
	EXPECT_EQ(Result::Fresh, dut.check(7, MS2NT(104)));

	// Never fresh again while the counter stands still, one restart per limit
	int restarts = 0;
	for (int ms = 105; ms < 125; ms++) {
		Result r = dut.check(7, MS2NT(ms));
		EXPECT_NE(Result::Fresh, r);
		restarts += r == Result::Restart;
	}
	EXPECT_EQ(4, restarts);

	EXPECT_EQ(Result::Fresh, dut.check(8, MS2NT(125)));
	EXPECT_EQ(Result::Fresh, dut.check(8, MS2NT(129)));
	EXPECT_EQ(Result::Restart, dut.check(8, MS2NT(130)));
}

TEST(AdcScanWatchdog, LongCpuFreezeIsNotAStoppedScan) {
	// Flash erase stops the CPU for a second on F4; the pending interrupt runs first after it
	AdcScanWatchdog dut;
	EXPECT_EQ(Result::Fresh, dut.check(7, MS2NT(100)));
	EXPECT_EQ(Result::Fresh, dut.check(8, MS2NT(1100)));
}

TEST(AdcScanWatchdog, CounterWraps) {
	AdcScanWatchdog dut;
	EXPECT_EQ(Result::Fresh, dut.check(0xFFFFFFFF, MS2NT(100)));
	EXPECT_EQ(Result::Fresh, dut.check(0, MS2NT(110)));
}
