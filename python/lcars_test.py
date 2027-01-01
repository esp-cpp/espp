"""Exercise the LCARS wheel through the public Python API."""

import gc
import unittest

from espp import lcars, render2d


def make_display():
    theme = lcars.Theme()
    theme.header = render2d.rgb565(255, 0, 0)
    return lcars.Display(240, 240, [lcars.Page("a", "ALPHA", "SAVE", "save"),
                                   lcars.Page("b", "BRAVO")], theme)


class TestDisplay(unittest.TestCase):
    def test_display_font(self):
        def picture(font=None):
            display = lcars.Display(240, 240, [lcars.Page("a", "A")], font=font)
            renderer = render2d.Renderer(240, 240)
            del font
            gc.collect()
            renderer.begin()
            display.draw_frame(renderer, lcars.Status("A", "A"))
            del display
            gc.collect()
            return renderer.picture()

        self.assertNotEqual(picture(), picture(render2d.font16))
        solid = picture(render2d.Font(8, 8, b"\xff" * 8, first="A"))
        blank = picture(render2d.Font(8, 8, bytes(8), first="A"))
        self.assertNotEqual(solid, blank)

    def test_page_fields_are_read_only(self):
        page = lcars.Page("a", "ALPHA", "SAVE", "save")
        fields = dict(id="a", title="ALPHA", button="SAVE", action="save")
        for field, value in fields.items():
            self.assertEqual(getattr(page, field), value)
            with self.assertRaises(AttributeError):
                setattr(page, field, value)
        self.assertIsNone(lcars.Page("b", "BRAVO").action)

    def test_status_can_be_updated_between_frames(self):
        status = lcars.Status()
        self.assertIsNone(status.tick)
        fields = dict(badge="SCI", message="READY", tag="LOG",
                      action=lcars.Visibility.Disabled, pressed=lcars.Key.Next,
                      badge_color=0x1234, tick=15)
        for field, value in fields.items():
            setattr(status, field, value)
            self.assertEqual(getattr(status, field), value)
        display = make_display()
        self.assertIsNone(display.press(lcars.Key.Activate, status))
        status.action = lcars.Visibility.Enabled
        self.assertEqual(display.press(lcars.Key.Activate, status), "save")
        status.tick += 1
        self.assertEqual(status.tick, 16)
        status.tick = None
        self.assertIsNone(status.tick)

    def test_theme_keywords(self):
        theme = lcars.Theme(header=0xf800, text=0x1234)
        self.assertEqual(theme.header, 0xf800)
        self.assertEqual(theme.text, 0x1234)
        self.assertEqual(theme.footer, lcars.Theme().footer)
        with self.assertRaises(TypeError):
            lcars.Theme(header=65536)

    def test_lifetime_and_controls(self):
        display = make_display()
        other = make_display()
        gc.collect()
        self.assertEqual(display.body, (28, 28, 208, 172))
        self.assertEqual(display.current, "a")
        self.assertEqual(display.hit_test(200, 220), lcars.Key.Activate)
        self.assertEqual(display.tap(200, 220), "save")
        for action in (lcars.Visibility.Hidden, lcars.Visibility.Disabled):
            state = lcars.Status(action=action)
            self.assertIsNone(display.hit_test(200, 220, state))
            self.assertIsNone(display.tap(200, 220, state))
            self.assertIsNone(display.press(lcars.Key.Activate, state))
        self.assertIsNone(display.tap(45, 220))
        self.assertEqual(display.current, "b")
        self.assertEqual(other.current, "a")
        self.assertIsNone(display.press(lcars.Key.Activate))
        self.assertFalse(display.select("missing"))
        display.press(lcars.Key.Previous)
        self.assertEqual(display.press(lcars.Key.Activate), "save")
        self.assertTrue(display.select("b"))

    def test_frame(self):
        renderer = render2d.Renderer(240, 240, strip_height=8, background=0)

        def draw(pressed=None):
            renderer.begin()
            display = make_display()
            renderer.clip(display.body)
            renderer.draw_text("76 %", (40, 80), size=2, color=65535)
            renderer.clip()
            display.draw_frame(renderer, lcars.Status("SCI", "READY", pressed=pressed, tick=1))
            self.assertEqual(renderer.counts.left_out, 0)
            return [i for i in range(renderer.strips) if renderer.has_changed(i)]

        self.assertTrue(draw())
        gc.collect()
        picture = renderer.picture()
        self.assertEqual(len(picture), 240 * 240 * 3)
        # Sample the left band before the first divider and compare both key gaps.
        self.assertEqual(picture[3 * 25:3 * 26], bytes([255, 0, 0]))
        for x in (29, 61):
            for y in (0, 205):
                start = 3 * (y * renderer.width + x)
                self.assertEqual(picture[start:start + 9], bytes(9))
        self.assertIn(bytes([255, 255, 255]), picture[80 * 720:96 * 720])
        self.assertFalse(draw())
        self.assertEqual(renderer.picture(), picture)
        changed = draw(lcars.Key.Activate)
        self.assertTrue(changed)
        self.assertGreaterEqual(min(changed), 205 // 8)
        self.assertNotEqual(renderer.picture(), picture)

    def test_invalid(self):
        page = lcars.Page("a", "ALPHA")
        for pages in ([], [page, page]):
            with self.assertRaises(ValueError):
                lcars.Display(240, 240, pages)
        with self.assertRaises(ValueError):
            lcars.Display(160, 240, [page])
        with self.assertRaises(ValueError):
            make_display().draw_frame(render2d.Renderer(320, 176))


if __name__ == "__main__":
    unittest.main()
