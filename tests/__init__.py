"""Tests of the inspection portal. They need neither Isaac Sim nor recorded data.

Run from the repository root with the Isaac Sim interpreter (it has numpy and the image libraries):

    python -m unittest discover -s tests                                     everything
    python -m unittest discover -s tests/unit/fusion -t .                    one directory
    python -m unittest tests.unit.fusion.lidar.test_motion                   one module
    python -m unittest tests.unit.fusion.lidar.test_motion.MotionEstimatorTests

A sub-directory needs `-t .`: the directories under unit/ are named after the packages they test.

  architecture/   rules about the repository itself: layer dependencies, truth and Isaac isolation, test layout
  unit/           one module at a time; the directories mirror the source tree
  integration/    several packages or processes together
  regression/     equivalence with frozen reference implementations
  fixtures/       synthetic data builders and fakes; test modules import from here, never from each other
"""
