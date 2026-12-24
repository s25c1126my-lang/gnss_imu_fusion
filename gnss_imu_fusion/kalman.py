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

"""Kalman filter for one-dimensional position and velocity."""


class KalmanAxis:
    """Estimate position and velocity along one axis."""

    def __init__(self):
        """Initialize the state and covariance."""
        # 位置と速度の初期値
        self.position = 0.0
        self.velocity = 0.0

        # 誤差共分散
        self.p00 = 4.0
        self.p01 = 0.0
        self.p11 = 1.0

        # 加速度ノイズの分散
        self.q = 1.0

        # GNSS位置観測ノイズの分散
        self.r = 4.0

    def predict(self, acceleration, dt):
        """Predict position and velocity from acceleration."""
        self.position += (
            self.velocity * dt
            + 0.5 * acceleration * dt ** 2
        )

        self.velocity += acceleration * dt

        # 誤差共分散の予測
        p00 = (
            self.p00
            + 2.0 * dt * self.p01
            + dt ** 2 * self.p11
            + self.q * dt ** 4 / 4.0
        )

        p01 = (
            self.p01
            + dt * self.p11
            + self.q * dt ** 3 / 2.0
        )

        p11 = self.p11 + self.q * dt ** 2

        self.p00 = p00
        self.p01 = p01
        self.p11 = p11

    def update(self, measurement):
        """Correct the estimated state using GNSS position."""
        # カルマンゲイン
        s = self.p00 + self.r

        k0 = self.p00 / s
        k1 = self.p01 / s

        # 予測値と観測値の差
        innovation = measurement - self.position

        # 位置と速度の補正
        self.position += k0 * innovation
        self.velocity += k1 * innovation

        # 誤差共分散の補正
        p00 = (1.0 - k0) * self.p00
        p01 = (1.0 - k0) * self.p01
        p11 = self.p11 - k1 * self.p01

        self.p00 = p00
        self.p01 = p01
        self.p11 = p11
