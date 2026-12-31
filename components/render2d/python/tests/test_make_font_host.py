#!/usr/bin/env python3
"""Tests of make_font.py: python components/render2d/python/tests/test_make_font_host.py"""

import pathlib
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

HERE = pathlib.Path(__file__).resolve().parent
TOOL = HERE.parent / "make_font.py"
sys.dont_write_bytecode = True
sys.path.insert(0, str(TOOL.parent))

import make_font  # noqa: E402


def run(*args):
    return subprocess.run([sys.executable, str(TOOL), *args], capture_output=True, encoding="utf-8",
                          check=False)


def numbers(text, name):
    """The numbers of an array in a header."""
    body = re.search(rf"{name}{{+\n(.*?)\n}}", text, re.S).group(1)
    return [int(word, 0) for word in re.findall(r"0x[0-9a-f]+|-?\d+", re.sub(r"//.*", "", body))]


class MakeFont(unittest.TestCase):
    def test_the_header_is_what_the_tool_writes(self):
        header = (HERE.parents[1] / "include" / "render2d_fonts.hpp").read_text(encoding="utf-8")
        self.assertTrue(header == make_font.builtin(), "run: python make_font.py --builtin -o "
                        "../include/render2d_fonts.hpp")
        self.assertEqual(run("--builtin").stdout, header)
        self.assertTrue(header.isascii())  # (so it does not matter how a shell writes it to a file)

    def test_a_header_has_the_pixels_of_the_letters(self):
        letters = "aW.°€ 7"
        for bits in (1, 2, 4):
            with self.subTest(bits=bits):
                done = run("--height", "21", "--name", "kMine", "--letters", letters, "--bits",
                           str(bits), "--weight", "1.75")
                self.assertEqual(done.returncode, 0, done.stderr)
                glyphs = make_font.make(letters, 21, 1.75, bits)
                self.assertEqual("".join(glyph.letter for glyph in glyphs), " .7Wa°€")
                data = numbers(done.stdout, "kMineLines")
                table = numbers(done.stdout, "kMineGlyphs")
                self.assertEqual(len(table), 6 * len(glyphs))
                self.assertEqual(numbers(done.stdout, "kMineMore"), [ord(c) for c in ".7Wa°€"])
                self.assertIn(f".bits = {bits},", done.stdout)
                self.assertIn(".height = 21,", done.stdout)
                self.assertIn(".first = ' ',", done.stdout)
                for i, glyph in enumerate(glyphs):
                    start, advance, left, top, width, height = table[6 * i : 6 * i + 6]
                    self.assertEqual((advance, left, top, height),
                                     (glyph.advance, glyph.left, glyph.top, len(glyph.rows)))
                    stride = (width * bits + 7) // 8
                    for y, row in enumerate(glyph.rows):
                        line = data[start + y * stride : start + (y + 1) * stride]
                        value = int.from_bytes(bytes(line), "big")
                        found = [value >> (8 * stride - bits * (x + 1)) & ((1 << bits) - 1)
                                 for x in range(width)]
                        self.assertEqual(found, row, glyph.letter)

    def test_all_letters_of_any_size_are_in_their_place(self):
        accents = "ÀÁÂÃÄÅÇÈÉÊËÌÍÎÏÑÒÓÔÕÖÙÚÛÜÝàáâãäåçèéêëìíîïñòóôõöùúûüýÿČčĎŇňŘřŠšŽžŞş"
        letters = "".join(sorted(set(make_font.STROKES) | set(accents)))
        for height in (10, 13, 17, 24, 41):
            weight = make_font.weight_for(height)
            for glyph in make_font.make(letters, height, weight, 2):
                with self.subTest(height=height, letter=glyph.letter):
                    if glyph.letter == " ":
                        self.assertEqual(glyph.rows, [])
                        continue
                    self.assertGreaterEqual(glyph.left, 1)
                    self.assertGreaterEqual(glyph.top, 0)
                    self.assertLessEqual(glyph.top + len(glyph.rows), height)
                    self.assertLess(glyph.left + len(glyph.rows[0]), glyph.advance)
                    # it is trimmed, and well to be seen
                    self.assertTrue(any(glyph.rows[0]) and any(glyph.rows[-1]))
                    self.assertTrue(any(row[0] for row in glyph.rows))
                    self.assertTrue(any(row[-1] for row in glyph.rows))
                    self.assertGreaterEqual(max(map(max, glyph.rows)), 2)
                    self.assertEqual(len({len(row) for row in glyph.rows}), 1)

    def test_upright_and_level_lines_are_sharp(self):
        for height, weight in ((16, 2), (24, 2), (32, 3), (48, 4)):
            glyphs = {glyph.letter: glyph for glyph in make_font.make("HLETi", height, weight, 4)}
            for letter in "HLE":
                with self.subTest(height=height, letter=letter):
                    rows = glyphs[letter].rows
                    self.assertEqual({part for row in rows for part in row}, {0, 15})
                    self.assertTrue(all(row[:weight] == [15] * weight for row in rows))

    def test_numbers_do_not_move(self):
        glyphs = make_font.make("0123456789:", 48, 4, 2)
        self.assertEqual(len({glyph.advance for glyph in glyphs if glyph.letter != ":"}), 1)

    def test_a_picture(self):
        with tempfile.TemporaryDirectory() as folder:
            path, header = (pathlib.Path(folder) / name for name in ("font.png", "font.hpp"))
            done = run("--height", "16", "--png", str(path), "--output", str(header))
            self.assertEqual((done.returncode, done.stdout, done.stderr), (0, "", ""))
            data = path.read_bytes()
            self.assertEqual(header.read_bytes().decode(), run("--height", "16").stdout)
        self.assertEqual(data[:8], b"\x89PNG\r\n\x1a\n")
        width, height = struct.unpack(">II", data[16:24])
        size = struct.unpack(">I", data[33:37])[0]
        self.assertEqual(len(zlib.decompress(data[41 : 41 + size])), height * (width + 1))

    def test_what_makes_no_sense_is_refused(self):
        for args, why in (
            (("--height", "9"), "--height"),
            (("--name", "kMine"), "--height"),
            (("--height", "201"), "--height"),
            (("--height", "20", "--weight", "0.1"), "--weight"),
            (("--height", "20", "--weight", "5"), "--weight"),
            (("--height", "20", "--bits", "3"), "--bits"),
            (("--height", "20", "--name", "my font"), "--name"),
            (("--height", "20", "--letters", "a一"), "U+4E00"),
            (("--height", "20", "--letters", "a\n"), "U+000A"),
        ):
            with self.subTest(args=args):
                done = run(*args)
                self.assertNotEqual(done.returncode, 0)
                self.assertEqual(done.stdout, "")
                self.assertIn(why, done.stderr)


if __name__ == "__main__":
    unittest.main()
