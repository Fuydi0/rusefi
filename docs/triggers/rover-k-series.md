# Rover K-Series flywheels: 14-3-13-2 and 4-11-5-12

The crank sensor of the Rover K-Series reads a ring of 36 positions, 10 crank
degrees apart, on the flywheel. Four positions are empty, so 32 teeth pass per
turn. Several flywheels exist. They differ only by where the empty positions are,
and they cannot be told apart from the outside of the engine.

## Which flywheel is it

Count the teeth between two empty positions, all the way round:

| Teeth between empty positions | Trigger Type | Usual ECU |
| --- | --- | --- |
| 14, 3, 13, 2 | **Rover K** | MEMS 2J and MEMS 3 |
| 4, 11, 5, 12 | **Rover K 4-11-5-12** | MEMS 1.9, early engines and 1.4 |
| 7, 10, 6, 9 | not supported | |
| 17, 17 | not supported | |

Finding a run of 11 teeth, or a run of 14, is enough to tell the first two apart.
Flywheels get swapped with gearboxes and clutches: count, do not deduce it from the
age of the car.

With the wrong Trigger Type the ECU never synchronizes. The engine does not start,
with no spark at a wrong angle.

## Configuration

- Assign the crank sensor to the **primary trigger input**.
- One edge of each tooth is used (`RiseOnly`). Inverting the trigger input selects the
  other edge and moves the timing by the width of a tooth.
- Keep Trigger Gap Override disabled: each definition supplies its own gaps.
- The crank wheel alone does not tell cylinder 1 from cylinder 4. Without a cam
  signal ignition is wasted spark and injection is not sequential.

## Position of the empty positions

Crank degrees after TDC of cylinders 1 and 4:

| Flywheel | Empty positions | Synchronization tooth | `tdcPosition` |
| --- | --- | --- | --- |
| 14-3-13-2 | 30, 60, 210, 250 | 70 | 290 |
| 4-11-5-12 | 0, 120, 180, 310 | 10 | 350 |

The angles come from the MEMS 3 calibration data described in the
[Caterham Lotus 7 Club](https://www.caterhamlotus7.club/forum/techtalk/mems3-ecu-flywheel-trigger-pattern-changes)
discussion. The [GEMS](https://www.gems.co.uk/gemsforum/download/file.php?id=14) and
[Speeduino](https://gitea.interbiznw.com/speeduino/wiki.js/src/commit/b9fa63b5b3cd3ddcaff91939abcb6c9da1c01af2/decoders/Rover.html)
decoder notes give the same tooth runs. They were read, not measured on an engine,
and they are given for the original sensor: **check the timing with a timing light
before enabling injection** and correct the difference with the trigger angle offset.

## Validation

The tests feed independent tooth positions through the decoder: start on any tooth,
80 to 8000 rpm, compression speed swings with interval jitter, missing and extra
pulses, and each wheel against the other decoder. These are synthetic signals, not a
recorded engine.

Tests: `unit_tests/tests/trigger/test_rover_k.cpp`.
