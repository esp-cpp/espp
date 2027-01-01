"""Draw a console with the same renderer and controls as the C++ examples."""

from pathlib import Path

from espp import lcars, render2d


def main():
    pages = [lcars.Page("power", "POWER"), lcars.Page("radio", "RADIO", "GAIN", "gain")]
    theme = lcars.Theme()
    theme.accent = render2d.rgb565(110, 232, 200)
    display = lcars.Display(320, 176, pages, theme, font=render2d.font16)
    renderer = render2d.Renderer(320, 176, background=theme.background)
    display.press(lcars.Key.Next)
    status = lcars.Status("LIVE", "LOW GAIN", tick=4)
    renderer.begin()
    renderer.clip(display.body)
    reading = "-42 DBM" if display.current == "radio" else "76 %"
    renderer.draw_text(reading, (72, 60), size=4, color=theme.accent)
    renderer.clip()
    display.draw_frame(renderer, status)
    Path("console.ppm").write_bytes(b"P6\n320 176\n255\n" + renderer.picture())


if __name__ == "__main__":
    main()
