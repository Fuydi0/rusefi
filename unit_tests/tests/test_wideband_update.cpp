/**
 * @file test_wideband_update.cpp
 *
 * Update of the on-board wideband controllers from a CAN bus at another speed than theirs, against simulated
 * controllers.
 */

#include "pch.h"

#include "wideband_update.h"
#include "../../firmware/controllers/can/wideband_firmware/for_rusefi/wideband_image.h"

#include <vector>

namespace {

constexpr size_t IMAGE_SIZE = sizeof(build_wideband_image_bin);

std::vector<uint8_t> read(const WidebandImage& image) {
	std::vector<uint8_t> bytes;
	for (size_t i = 0; i < IMAGE_SIZE; i++) {
		bytes.push_back(image[i]);
	}
	return bytes;
}

// Check done by the bootloader of the controller before it starts a firmware
bool isAcceptedByBootloader(const std::vector<uint8_t>& bytes) {
	const uint32_t crc = crc32(bytes.data(), IMAGE_SIZE - 4);
	const uint8_t* stored = &bytes[IMAGE_SIZE - 4];
	return crc == (((uint32_t)stored[0] << 24) | (stored[1] << 16) | (stored[2] << 8) | stored[3]);
}

struct Controller {
	enum class State { Firmware, Restarting, Listening, Bootloader };

	can_baudrate_e firmwareRate;
	bool isOldFirmware = false;
	State state = State::Firmware;
	int restartedAt = 0;

	can_baudrate_e rate() const {
		return state == State::Firmware ? firmwareRate : B500KBPS;
	}

	void restart(int now) {
		state = State::Restarting;
		restartedAt = now;
	}

	void update(int now) {
		if (state == State::Restarting && now - restartedAt >= 20) {
			state = State::Listening;
		}
		// 20 blinks of 40 ms, then the firmware starts
		if (state == State::Listening && now - restartedAt >= 820) {
			state = State::Firmware;
		}
	}
};

struct FakeLink {
	std::vector<Controller> controllers;
	can_baudrate_e rate = B1MBPS;
	int now = 0;

	void sleepMs(int ms) {
		now += ms;
		for (auto& c : controllers) {
			c.update(now);
		}
	}

	// the reader thread of the ECU takes up to 100 ms to stop
	void setRate(can_baudrate_e newRate) {
		sleepMs(101);
		rate = newRate;
	}

	bool finish(bool isAcked, int timeoutMs) {
		sleepMs(isAcked ? 1 : timeoutMs);
		return isAcked;
	}

	bool requestReboot(int timeoutMs) {
		bool isAcked = false;
		for (auto& c : controllers) {
			if (c.rate() == rate && c.state == Controller::State::Firmware && !c.isOldFirmware) {
				c.restart(now);
				isAcked = true;
			}
		}
		return finish(isAcked, timeoutMs);
	}

	bool requestBootloader(int timeoutMs) {
		bool isAcked = false;
		for (auto& c : controllers) {
			if (c.rate() != rate) {
				continue;
			}
			if (c.state == Controller::State::Firmware && c.isOldFirmware) {
				c.restart(now);
				isAcked = true;
			} else if (c.state == Controller::State::Listening || c.state == Controller::State::Bootloader) {
				c.state = Controller::State::Bootloader;
				isAcked = true;
			}
		}
		return finish(isAcked, timeoutMs);
	}
};

} // namespace

TEST(WidebandUpdate, ImageIsUntouchedAt500k) {
	WidebandImage image(build_wideband_image_bin, IMAGE_SIZE);
	ASSERT_TRUE(image.setRate(B500KBPS));
	const auto bytes = read(image);
	EXPECT_EQ(0, memcmp(bytes.data(), build_wideband_image_bin, IMAGE_SIZE));
	EXPECT_TRUE(isAcceptedByBootloader(bytes));
}

TEST(WidebandUpdate, ImageFor1MDiffersByItsBitTimingOnly) {
	WidebandImage image(build_wideband_image_bin, IMAGE_SIZE);
	ASSERT_TRUE(image.setRate(B1MBPS));
	const auto bytes = read(image);
	EXPECT_TRUE(isAcceptedByBootloader(bytes));

	std::vector<size_t> changed;
	for (size_t i = 0; i < IMAGE_SIZE - 4; i++) {
		if (bytes[i] != build_wideband_image_bin[i]) {
			changed.push_back(i);
		}
	}
	ASSERT_FALSE(changed.empty());
	const size_t btrOffset = changed.front() & ~3u;
	EXPECT_LT(changed.back(), btrOffset + 4);

	// BTR of the bxCAN peripheral, clocked at 48 MHz
	const uint32_t btr = bytes[btrOffset] | (bytes[btrOffset + 1] << 8) | (bytes[btrOffset + 2] << 16)
		| ((uint32_t)bytes[btrOffset + 3] << 24);
	const int prescaler = (btr & 0x3FF) + 1;
	const int segment1 = ((btr >> 16) & 0xF) + 1;
	const int segment2 = ((btr >> 20) & 0x7) + 1;
	const int jump = ((btr >> 24) & 0x3) + 1;
	const int quanta = 1 + segment1 + segment2;
	EXPECT_EQ(1000000, 48000000 / prescaler / quanta);
	EXPECT_EQ(0, 48000000 % (prescaler * quanta));
	EXPECT_NEAR(0.75f, (float)(1 + segment1) / quanta, 0.01f);
	EXPECT_LE(jump, segment2);
	// neither silent nor loop back
	EXPECT_EQ(0u, btr >> 30);
}

TEST(WidebandUpdate, UnknownImageOrSpeedIsRefused) {
	WidebandImage image(build_wideband_image_bin, IMAGE_SIZE);
	EXPECT_FALSE(image.setRate(B250KBPS));

	const std::vector<uint8_t> other(IMAGE_SIZE, 0xFF);
	WidebandImage unknown(other.data(), other.size());
	EXPECT_FALSE(unknown.setRate(B1MBPS));
	EXPECT_TRUE(unknown.setRate(B500KBPS));
}

// First update of a new board, later updates, and one controller replaced: always all of them in their bootloader
TEST(WidebandUpdate, AllControllersReachTheirBootloader) {
	for (can_baudrate_e first : {B500KBPS, B1MBPS}) {
		for (can_baudrate_e second : {B500KBPS, B1MBPS}) {
			for (bool isOld : {false, true}) {
				if (isOld && second != B500KBPS) {
					continue;
				}
				SCOPED_TRACE(testing::Message() << first << " " << second << " " << isOld);
				FakeLink link;
				link.controllers = {{first}, {second, isOld}};
				EXPECT_TRUE(enterAllWidebandBootloaders(link));
				EXPECT_EQ(B500KBPS, link.rate);
				for (const auto& c : link.controllers) {
					EXPECT_EQ(Controller::State::Bootloader, c.state);
				}
			}
		}
	}

	FakeLink nobody;
	EXPECT_FALSE(enterAllWidebandBootloaders(nobody));
}
