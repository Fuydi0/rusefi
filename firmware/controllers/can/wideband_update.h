/**
 * @file wideband_update.h
 * @brief Firmware update of the on-board wideband controllers on a CAN bus which does not run at 500 kbit/s.
 *
 * The on-board controllers sit on the CAN bus of the car, but their published firmware and their bootloader only
 * speak 500 kbit/s. On a faster bus they are worse than silent: every frame looks broken to them, and the error
 * flags they answer with break it for everybody.
 *
 * The bit rate of their firmware is a constant, so the ECU writes the one of its own bus into the image that it sends
 * them. Their bootloader stays as it is: the ECU speaks 500 kbit/s to it for the time of the update.
 *
 * Nothing here touches hardware, so that the unit tests can run it against simulated controllers.
 */

#pragma once

#include <cstdint>
#include <cstring>

#include <rusefi/crc.h>

// The only speed of the bootloader, and of the firmware as published
static constexpr can_baudrate_e WIDEBAND_NATIVE_RATE = B500KBPS;

static inline bool isWidebandRateSupported(can_baudrate_e busRate) {
	return busRate == WIDEBAND_NATIVE_RATE || busRate == B1MBPS;
}

/**
 * Image of the wideband firmware, with the bit rate of the bus in place of the original one.
 */
class WidebandImage {
public:
	WidebandImage(const uint8_t* image, size_t size) : m_image(image), m_size(size) { }

	// False if this image cannot be adapted: do not send it
	bool setRate(can_baudrate_e busRate) {
		m_isPatched = false;
		if (busRate == WIDEBAND_NATIVE_RATE) {
			return true;
		}
		if (busRate != B1MBPS || m_size <= CRC_SIZE) {
			return false;
		}

		// CANConfig of the controller: MCR (ABOM, AWUM, TXFP) then BTR for 500 kbit/s. It has to be there exactly once.
		static constexpr uint8_t nativeConfig[8] = {0x64, 0, 0, 0, 0x05, 0x00, 0x1C, 0x00};
		size_t found = 0;
		for (size_t i = 0; i + sizeof(nativeConfig) <= m_size - CRC_SIZE; i += 4) {
			if (memcmp(m_image + i, nativeConfig, sizeof(nativeConfig)) == 0) {
				m_btrOffset = i + 4;
				found++;
			}
		}
		if (found != 1) {
			return false;
		}

		uint32_t crc = crc32inc(m_image, 0, m_btrOffset);
		crc = crc32inc(btr1M, crc, sizeof(btr1M));
		const size_t next = m_btrOffset + sizeof(btr1M);
		crc = crc32inc(m_image + next, crc, m_size - CRC_SIZE - next);
		for (size_t i = 0; i < CRC_SIZE; i++) {
			m_crc[i] = crc >> (24 - 8 * i);
		}

		m_isPatched = true;
		return true;
	}

	uint8_t operator[](size_t offset) const {
		if (m_isPatched) {
			if (offset >= m_btrOffset && offset < m_btrOffset + sizeof(btr1M)) {
				return btr1M[offset - m_btrOffset];
			}
			if (offset >= m_size - CRC_SIZE) {
				return m_crc[offset - (m_size - CRC_SIZE)];
			}
		}
		return m_image[offset];
	}

private:
	static constexpr size_t CRC_SIZE = 4;

	// 1 Mbit/s from 48 MHz: 16 time quanta, sampled at 75 %, resynchronized by up to 4 quanta. The controller runs on
	// its internal oscillator, so the timing gives it as much tolerance as it can: about 2 % instead of 0.6 %.
	static constexpr uint32_t BTR_1M = (3 << 24) | (3 << 20) | (10 << 16) | 2;
	static constexpr uint8_t btr1M[4] = {BTR_1M & 0xFF, (BTR_1M >> 8) & 0xFF, (BTR_1M >> 16) & 0xFF, BTR_1M >> 24};

	const uint8_t* const m_image;
	const size_t m_size;
	bool m_isPatched = false;
	size_t m_btrOffset = 0;
	uint8_t m_crc[CRC_SIZE] = {};
};

/**
 * Brings all the on-board controllers into their bootloader, whichever speed their firmware speaks: the bus of the car
 * once they have been updated, 500 kbit/s before. All of them together, because one which keeps running at the other
 * speed would disturb the update of its neighbour.
 *
 * Leaves the ECU at 500 kbit/s. After a power-up or a reset the bootloader listens for 0.8 s, which bounds the time
 * that this sequence can take.
 *
 * Link provides:
 *  void setRate(can_baudrate_e)
 *  bool requestReboot(int timeoutMs)	all controllers to reboot. True once acknowledged.
 *  bool requestBootloader(int timeoutMs)	controllers in their bootloader to stay in it. True once acknowledged.
 *  void sleepMs(int)
 */
template <typename Link>
bool enterAllWidebandBootloaders(Link& link) {
	// Controllers already updated
	link.requestReboot(100);

	link.setRate(WIDEBAND_NATIVE_RATE);
	// Controllers as delivered
	link.requestReboot(100);
	// Firmware from before September 2025 only knows this request, and reboots on it
	link.requestBootloader(100);

	link.sleepMs(200);
	return link.requestBootloader(1000);
}
