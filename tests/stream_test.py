import math
import unittest
from unittest import mock

from robot import stream
from robot.robots import arm


class ScalarsTest(unittest.TestCase):
    def test_a_frame_is_one_entity_per_group(self) -> None:
        with mock.patch.object(stream, "rr") as rr:
            scalars = stream.Scalars()
            for name, value in [("torque/a", 1), ("torque/b", 2), ("sim/step_ms", 3)]:
                scalars.add(name, value)
            scalars.send()
            logged = {c.args[0]: c.args[1] for c in rr.log.call_args_list}
            self.assertEqual(set(logged), {"torque", "sim"})  # styles and values
            rr.Scalars.assert_any_call([1.0, 2.0])
            rr.SeriesLines.assert_any_call(names=["a", "b"])
            rr.reset_mock()
            scalars.add("torque/b", 5)  # a missing series is a gap
            scalars.send()
            values = rr.Scalars.call_args.args[0]
            self.assertTrue(math.isnan(values[0]))
            self.assertEqual(values[1], 5.0)
            rr.SeriesLines.assert_not_called()  # nothing new to name


class PackTest(unittest.TestCase):
    def test_draws_at_the_rate_and_skips_the_frames_between(self) -> None:
        viewer = mock.Mock()
        with mock.patch.object(stream, "rr") as rr:
            stream.pack(viewer, rate=1000)
            draw = mock.Mock()
            viewer.add_overlay(draw)
            clock = iter([0.0, 0.0005, 0.002])
            with mock.patch.object(stream.time, "perf_counter", lambda: next(clock)):
                for _ in range(3):
                    viewer.log_scalar("torque/a", 1.0)
                    viewer.log_state(None)
                    viewer.end_frame()
            sent = [c for c in rr.log.call_args_list if c.args[0] == "torque"]
            self.assertEqual(
                draw.call_args_list, [mock.call(None, True), mock.call(None, False)]
            )
            # Styled once, then values on the first and third frames only.
            self.assertEqual(len(sent), 3)

    def test_a_cycle_at_the_rate_draws_even_a_little_early(self) -> None:
        self.assertTrue(stream.due(0.0, 0.0195, rate=50))
        self.assertFalse(stream.due(0.0, 0.01, rate=50))  # 100 Hz: every other

    def test_logs_the_rate_it_draws_at(self) -> None:
        viewer = mock.Mock()
        with mock.patch.object(stream, "rr") as rr:
            stream.pack(viewer, rate=50)
            clock = iter([0.0, 0.02, 0.04])
            with mock.patch.object(stream.time, "perf_counter", lambda: next(clock)):
                for _ in range(3):
                    viewer.log_state(None)
                    viewer.end_frame()
            rates = [
                c
                for c in rr.log.call_args_list
                if c.args[0] == "rate" and not c.kwargs.get("static")
            ]
            self.assertEqual(len(rates), 2)  # none before a second frame
            self.assertAlmostEqual(rr.Scalars.call_args.args[0][0], 50.0)


class RateTest(unittest.TestCase):
    def test_counts_per_second_smoothed(self) -> None:
        rate = stream.Rate()
        self.assertEqual(rate.tick(0.0, 10), 0.0)  # nothing to measure from yet
        self.assertAlmostEqual(rate.tick(0.02, 10), 500.0)
        self.assertAlmostEqual(rate.tick(0.04, 5), 475.0)


class BodiesTest(unittest.TestCase):
    def test_arm_colors_survive_resend_and_restore_without_tinting_payload(self):
        import newton

        with (
            mock.patch("rerun.connect_grpc"),
            mock.patch.object(stream.rr, "log") as log,
            mock.patch.object(stream.rr, "send_blueprint"),
        ):
            viewer = newton.viewer.ViewerRerun(address="x", serve_web_viewer=False)
            resend = stream.pack(viewer)
            model = arm.ROBOT.model(1.0, True, "cpu")
            viewer.set_model(model)

            def colors():
                return {
                    c.args[0]: c.args[1].albedo_factor.as_arrow_array().to_pylist()
                    for c in log.call_args_list
                    if isinstance(c.args[1], stream.rr.Mesh3D)
                }

            original = colors()
            log.reset_mock()
            scale = arm.zones.scale(arm._benchmark_parts(), "mass", "Extended")
            viewer.recolor(scale.colors)
            tinted = colors()
            self.assertEqual(len(original) - len(tinted), 1)
            self.assertIn("/thumb/", next(iter(original.keys() - tinted.keys())))
            faded = 0
            for path, actual in tinted.items():
                expected = scale.colors[path.split("/")[3]]
                alpha = original[path][0] & 0xFF  # a see-through part stays so
                faded += alpha < 255
                self.assertEqual(actual, [int.from_bytes([*expected, alpha], "big")])
            self.assertGreater(faded, 0)
            log.reset_mock()
            resend()
            self.assertEqual(colors(), original | tinted)
            viewer.recolor({})
            self.assertEqual(colors(), original)

    def test_weight_caption_follows_the_thumb_and_resends_with_the_meshes(self):
        import newton

        with (
            mock.patch("rerun.connect_grpc"),
            mock.patch.object(stream.rr, "log") as log,
            mock.patch.object(stream.rr, "send_blueprint"),
        ):
            viewer = newton.viewer.ViewerRerun(address="x", serve_web_viewer=False)
            resend = stream.pack(viewer)
            viewer.set_model(arm.ROBOT.model(1.21, False, "cpu"))
            resend()
            captions = [c for c in log.call_args_list if "/caption" in c.args[0]]
            self.assertEqual(len(captions), 2)
            for call in captions:
                self.assertTrue(call.args[0].startswith("/model/bodies/thumb/"))
                self.assertTrue(call.kwargs["static"])
                tag = call.args[1]
                self.assertEqual(tag.labels.as_arrow_array().to_pylist(), ["1.2kg"])
                self.assertAlmostEqual(
                    tag.positions.as_arrow_array().to_pylist()[0][0],
                    arm.ROBOT.fingertips.tip_at[0],
                )

    def test_the_arm_is_meshes_under_one_transform_per_body(self) -> None:
        import newton

        with (
            mock.patch("rerun.connect_grpc"),
            mock.patch.object(stream, "rr") as rr,
        ):
            viewer = newton.viewer.ViewerRerun(address="x", serve_web_viewer=False)
            resend = stream.pack(viewer)
            model = arm.ROBOT.model(0.0, False, "cpu")
            viewer.set_model(model)
            parts = [c for c in rr.log.call_args_list if c.kwargs.get("static")]
            # Every shape, including each claw segment, logged once.
            self.assertEqual(len(parts), model.shape_count)
            self.assertTrue(all("/model/bodies/" in c.args[0] for c in parts))
            rr.reset_mock()
            viewer.log_state(model.state())
            moving = {c.args[0] for c in rr.log.call_args_list}
            self.assertLessEqual(len(moving), model.body_count)
            self.assertTrue(all(p.count("/") == 3 for p in moving))  # bodies only
            rr.reset_mock()
            resend()
            self.assertEqual(
                len([c for c in rr.log.call_args_list if c.kwargs.get("static")]),
                len(parts),
            )


if __name__ == "__main__":
    unittest.main()
