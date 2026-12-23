# SPDX-FileCopyrightText: 2026 Takumi Yokoyama
# SPDX-License-Identifier: BSD-3-Clause

"""Unit tests for the Kalman filter."""

import pytest

from gnss_imu_fusion.kalman import KalmanAxis


def test_initial_state():
    """Check the initial position and velocity."""
    k = KalmanAxis()

    assert k.position == 0.0
    assert k.velocity == 0.0


def test_zero_acceleration():
    """Check the state without acceleration."""
    k = KalmanAxis()
    k.predict(0.0, 1.0)

    assert k.position == 0.0
    assert k.velocity == 0.0


def test_constant_acceleration():
    """Check position and velocity prediction."""
    k = KalmanAxis()
    k.predict(1.0, 1.0)

    assert k.position == pytest.approx(0.5)
    assert k.velocity == pytest.approx(1.0)


def test_negative_acceleration():
    """Check movement in the negative direction."""
    k = KalmanAxis()
    k.predict(-1.0, 1.0)

    assert k.position == pytest.approx(-0.5)
    assert k.velocity == pytest.approx(-1.0)


def test_gnss_correction():
    """Check position correction using GNSS."""
    k = KalmanAxis()
    k.predict(1.0, 1.0)
    k.update(0.0)

    assert k.position == pytest.approx(0.2162162162)
    assert k.velocity == pytest.approx(0.9189189189)


def test_multiple_predictions():
    """Check repeated position predictions."""
    k = KalmanAxis()

    for _ in range(10):
        k.predict(1.0, 0.1)

    assert k.position == pytest.approx(0.5)
    assert k.velocity == pytest.approx(1.0)
