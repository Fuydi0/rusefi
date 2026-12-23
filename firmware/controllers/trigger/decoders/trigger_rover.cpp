/*
 * @file trigger_rover.cpp
 *
 * @date Dec 27, 2015
 * @author PhilTheGeek
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#include "pch.h"

#include "trigger_rover.h"

/**
 * https://en.wikipedia.org/wiki/Rover_K-series_engine
 * The 14-3-13-2 flywheel. See docs/triggers/rover-k-series.md
 */
void initializeRoverK(TriggerWaveform *s) {
	s->initialize(FOUR_STROKE_CRANK_SENSOR, SyncEdge::RiseOnly);

	// The four empty positions are reported 30, 60, 210 and 250 degrees after cylinders 1 and 4 TDC. The decoder
	// synchronizes on the tooth that follows the 60 degree one, at 70 degrees. To confirm with a timing light.
	s->tdcPosition = 360 - 70;

	float tooth = 20;

	s->setTriggerSynchronizationGap(2.0);
	// wow that's odd
	s->setSecondTriggerSynchronizationGap2(0.0001f, 100000);
	s->setThirdTriggerSynchronizationGap(2);

	float base = 0;

	for (int i = 0; i < 2; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}
	base += tooth;
	for (int i = 0; i < 2; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}
	base += tooth;
	for (int i = 0; i < 14; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}
	base += tooth;
	for (int i = 0; i < 3; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}
	base += tooth;
	for (int i = 0; i < 11; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}

}

/**
 * The other common K-Series flywheel: 36 positions, four of them empty, read once per crank turn.
 * In running order the teeth come as 11, 5, 12, 4. TT_ROVER_K is the 14-3-13-2 flywheel.
 * See docs/triggers/rover-k-series.md for how to tell them apart.
 */
void initializeRoverK_4_11_5_12(TriggerWaveform *s) {
	s->initialize(FOUR_STROKE_CRANK_SENSOR, SyncEdge::RiseOnly);

	// Synchronize on the first tooth that follows the 4-tooth run. Interval ratios, most recent first:
	// after 4 teeth: 2, 1, 1, 0.5
	// after 5 teeth: 2, 1, 1, 1, and the same after 11 or 12 teeth
	// Limits sit at the geometric mean of the two values to tell apart, for the widest margin while cranking.
	s->setTriggerSynchronizationGap3(/*gapIndex*/0, 1.41f, 3);
	s->setTriggerSynchronizationGap3(/*gapIndex*/1, 0.71f, 1.41f);
	s->setTriggerSynchronizationGap3(/*gapIndex*/2, 0.71f, 1.41f);
	s->setTriggerSynchronizationGap3(/*gapIndex*/3, 0.3f, 0.71f);

	// The four empty positions are reported 0, 120, 180 and 310 degrees after cylinders 1 and 4 TDC. The decoder
	// synchronizes on the tooth that follows the 0 degree one, at 10 degrees. To confirm with a timing light.
	s->tdcPosition = 360 - 10;

	constexpr float tooth = 20;
	constexpr int runs[] = {11, 5, 12, 4};

	float base = 0;
	for (int teeth : runs) {
		// empty position
		base += tooth;
		for (int i = 0; i < teeth; i++) {
			s->addEvent720(base + tooth / 2, TriggerValue::RISE);
			s->addEvent720(base + tooth, TriggerValue::FALL);
			base += tooth;
		}
	}
}
