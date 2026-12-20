"""What every instrument camera has in common: sim/acquisition/camera_common.py.

The part that needs pinning is `channel_texture`. The two capture classes build their render products
differently -- `every_update` keeps Replicator's wrapper under `channel['product']`, `rtx_multitick` has
a `CameraSensor` whose public `render_product` is a USD prim with no switch on it -- and the first
version of this module read `product` alone. Both `sensors.rgb` and `sensors.thermal` are
`rtx_multitick`, so that version found nothing for ANY of the five gantry cameras and reported a
complete, entirely successful pause. The tests below are the ones that would have caught it.

No Kit here: the shapes are stubbed, because what is being checked is which attribute is read in which
order, not what Kit does with it (that is measured by `tools/sim_probe.py --mode render-load
--verify-pause`, see wip/explore/FINDINGS_render_product_pause.md).
"""
from __future__ import annotations

import unittest

from sim.acquisition.camera_common import (channel_texture, detach_and_destroy, set_channels_rendering,
                                           set_texture_rendering, tick_rate)


class FakeTexture:
    """An IHydraTexture: the object that actually carries the switch."""

    def __init__(self, enabled=True, *, honours=True):
        self.enabled = enabled
        self.honours = honours          # False: Kit accepts the call and does not act on it
        self.calls = []

    def set_updates_enabled(self, value):
        self.calls.append(bool(value))
        if self.honours:
            self.enabled = bool(value)

    def get_updates_enabled(self):
        return self.enabled


class FakeReplicatorProduct:
    """What rep.create.render_product returns: a wrapper carrying `hydra_texture`."""

    def __init__(self, texture):
        self.hydra_texture = texture
        self.path = '/Render/Replicator'
        self.destroyed = 0

    def destroy(self):
        self.destroyed += 1


class FakeSensor:
    """A CameraSensor: its product is a USD prim, and the wrapper is private."""

    def __init__(self, texture):
        self._hydra_texture = FakeReplicatorProduct(texture)
        self.render_product = object()        # the UsdRender.Product prim: no switch on it


class FakeAttachment:
    def __init__(self, fails=False):
        self.detached = 0
        self.fails = fails

    def detach(self):
        self.detached += 1
        if self.fails:
            raise RuntimeError('detach failed')


class ChannelTextureTests(unittest.TestCase):
    def test_an_every_update_channel_exposes_its_texture_directly(self):
        texture = FakeTexture()
        channel = dict(product=FakeReplicatorProduct(texture), sensor=None)
        self.assertIs(channel_texture(channel), texture)

    def test_a_multitick_channel_is_reached_through_the_sensors_private_wrapper(self):
        """The regression: thermal and multi-tick RGB store `sensor`, never `product`."""
        texture = FakeTexture()
        channel = dict(camera=object(), sensor=FakeSensor(texture), writer=object())
        self.assertIs(channel_texture(channel), texture)

    def test_the_public_render_product_is_not_mistaken_for_the_switch(self):
        """`CameraSensor.render_product` is a USD prim; reading it instead gives an object with no switch."""
        channel = dict(sensor=FakeSensor(FakeTexture()))
        self.assertFalse(hasattr(channel['sensor'].render_product, 'set_updates_enabled'))
        self.assertTrue(hasattr(channel_texture(channel), 'set_updates_enabled'))

    def test_a_multitick_channel_that_also_stores_product_is_still_reached(self):
        """The robot payload sets `product` to `sensor.render_product` -- the USD prim, which has no
        switch. Reading `product` first would find that prim and answer None for a pausable channel."""
        texture = FakeTexture()
        sensor = FakeSensor(texture)
        channel = dict(product=sensor.render_product, sensor=sensor, tick_rate=30.0)
        self.assertIs(channel_texture(channel), texture)

    def test_a_channel_with_neither_has_no_texture(self):
        self.assertIsNone(channel_texture(dict(writer=object())))
        self.assertIsNone(channel_texture(dict(product=None, sensor=None)))


class SetChannelsRenderingTests(unittest.TestCase):
    def _channels(self, **kw):
        return dict(rgb_left=dict(product=FakeReplicatorProduct(FakeTexture(**kw)), sensor=None),
                    thermal_left=dict(sensor=FakeSensor(FakeTexture(**kw))))

    def test_both_shapes_are_switched_by_one_call(self):
        channels = self._channels()
        states = set_channels_rendering(channels, False, label='gantry')
        self.assertEqual(states, dict(rgb_left=False, thermal_left=False))
        self.assertEqual(sorted(states), ['rgb_left', 'thermal_left'])

    def test_resuming_reports_every_stream_enabled(self):
        channels = self._channels(enabled=False)
        self.assertEqual(set_channels_rendering(channels, True), dict(rgb_left=True, thermal_left=True))

    def test_the_state_is_read_back_from_kit_not_assumed(self):
        """A pause Kit accepts and ignores must raise, not read as success: otherwise it looks like a
        mysteriously slow mission rather than an error."""
        channels = self._channels(honours=False)
        with self.assertRaises(RuntimeError) as caught:
            set_channels_rendering(channels, False, label='gantry')
        self.assertIn('Kit reports otherwise', str(caught.exception))

    def test_a_channel_whose_switch_cannot_be_found_raises(self):
        """The exact failure of the first version: skipping it silently returned {} and 'success'."""
        channels = self._channels()
        channels['acoustic_left'] = dict(writer=object())
        with self.assertRaises(RuntimeError) as caught:
            set_channels_rendering(channels, False, label='gantry')
        self.assertIn('acoustic_left', str(caught.exception))

    def test_an_empty_table_is_not_an_error(self):
        """A capture with no cameras configured has nothing to pause and nothing to report."""
        self.assertEqual(set_channels_rendering({}, False), {})


class SetTextureRenderingTests(unittest.TestCase):
    def test_it_returns_what_the_texture_reports_afterwards(self):
        texture = FakeTexture()
        self.assertFalse(set_texture_rendering(texture, False))
        self.assertEqual(texture.calls, [False])
        self.assertTrue(set_texture_rendering(texture, True))

    def test_without_a_getter_the_requested_state_is_returned(self):
        class WriteOnly:
            def set_updates_enabled(self, value):
                self.value = value
        self.assertFalse(set_texture_rendering(WriteOnly(), False))


class DetachAndDestroyTests(unittest.TestCase):
    def test_a_replicator_product_is_destroyed_and_a_sensors_is_not(self):
        """A CameraSensor's render_product is a USD prim: destroy() on it raises at teardown. Both the
        RGB path and the payload path had to learn this separately."""
        product = FakeReplicatorProduct(FakeTexture())
        writer = FakeAttachment()
        detach_and_destroy(dict(product=product, writer=writer, sensor=None))
        self.assertEqual(writer.detached, 1)
        self.assertEqual(product.destroyed, 1)

        owned = FakeReplicatorProduct(FakeTexture())
        detach_and_destroy(dict(product=owned, sensor=FakeSensor(FakeTexture())))
        self.assertEqual(owned.destroyed, 0)

    def test_a_failing_detach_does_not_stop_the_teardown(self):
        """Teardown must not mask the result of the run."""
        product = FakeReplicatorProduct(FakeTexture())
        annotator = FakeAttachment(fails=True)
        detach_and_destroy(dict(product=product, annotator=annotator, sensor=None))
        self.assertEqual(annotator.detached, 1)
        self.assertEqual(product.destroyed, 1)

    def test_missing_attachments_are_skipped(self):
        detach_and_destroy(dict(product=None, sensor=None))      # must not raise


class TickRateTests(unittest.TestCase):
    def test_multitick_ticks_at_the_profile_rate(self):
        self.assertEqual(tick_rate('rtx_multitick', 20.0), 20.0)

    def test_every_update_has_no_tick(self):
        self.assertEqual(tick_rate('every_update', 20.0), 0.0)

    def test_an_unknown_mode_is_treated_as_every_update(self):
        self.assertEqual(tick_rate('', 30.0), 0.0)


if __name__ == '__main__':
    unittest.main()
