import unittest

from tasks.ball_collect.kinematics import TurnScaledMecanum


class FakeModel:
    def __init__(self):
        self.last_inverse = None

    def inverse(self, velocity, limit):
        self.last_inverse = (tuple(velocity), limit)
        return [velocity[0], velocity[1], velocity[2]]

    def forward(self, angles):
        return (0.1, 0.2, 0.3)


class TurnScaledTest(unittest.TestCase):
    def test_scales_only_yaw_and_keeps_translation(self):
        model = FakeModel()
        wrapped = TurnScaledMecanum(model, 2.0)
        wrapped.inverse((1.0, 2.0, 0.4), 5.0)
        self.assertEqual(model.last_inverse, ((1.0, 2.0, 0.2), 5.0))
        vx, vy, wz = wrapped.forward([1.0, 2.0, 3.0, 4.0])
        self.assertEqual((vx, vy), (0.1, 0.2))
        self.assertAlmostEqual(wz, 0.6)

    def test_rejects_non_positive_scale(self):
        with self.assertRaises(ValueError):
            TurnScaledMecanum(FakeModel(), 0)


if __name__ == "__main__":
    unittest.main()
