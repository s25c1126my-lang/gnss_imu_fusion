# Copyright 2026 Takumi Yokoyama
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Takumi Yokoyama nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# SPDX-FileCopyrightText: 2026 Takumi Yokoyama
# SPDX-License-Identifier: BSD-3-Clause

"""Unit tests for the Kalman filter."""

from gnss_imu_fusion.kalman import KalmanAxis
import pytest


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
