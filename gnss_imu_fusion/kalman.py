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
