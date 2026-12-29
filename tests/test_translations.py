import json
import re
import unittest
from html.parser import HTMLParser
from pathlib import Path


DATA = Path(__file__).resolve().parents[1] / "data"


class VisibleText(HTMLParser):
    def __init__(self):
        super().__init__()
        self.skipped = 0
        self.texts = set()

    def handle_starttag(self, tag, attrs):
        if tag in ("script", "style"):
            self.skipped += 1
        self.texts.update(
            value for name, value in attrs
            if name in ("title", "aria-label", "placeholder", "data-tip") and value
        )

    def handle_endtag(self, tag):
        if tag in ("script", "style"):
            self.skipped -= 1

    def handle_data(self, data):
        if not self.skipped and data.strip():
            self.texts.add(data.strip())


class TranslationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.english = json.loads((DATA / "lang-en.json").read_text(encoding="utf-8"))
        cls.dutch = json.loads((DATA / "lang-nl.json").read_text(encoding="utf-8"))

    def test_languages_have_matching_keys_and_placeholders(self):
        self.assertEqual(self.english.keys(), self.dutch.keys())
        for key in self.english:
            placeholders = set(re.findall(r"\{[^{}]+\}", key))
            for language in (self.english, self.dutch):
                with self.subTest(key=key):
                    self.assertEqual(placeholders, set(re.findall(r"\{[^{}]+\}", language[key])))

    def test_static_page_text_has_a_translation(self):
        untranslated = {"--", "0°C", "30°C", "°C", "×", "ESP OpenTherm Control"}
        parser = VisibleText()
        for filename in ("index.html", "settings.html", "debug.html", "directory.html"):
            parser.feed((DATA / filename).read_text(encoding="utf-8-sig"))
        self.assertEqual(parser.texts - self.dutch.keys() - untranslated, set())

    def test_upload_page_text_has_a_translation(self):
        source = (DATA.parent / "src" / "main.cpp").read_text(encoding="utf-8")
        upload_page = source.split("void sendUploadPage(", 1)[1].split("void sendUploadForm(", 1)[0]
        fragments = re.findall(r'R"rawliteral\((.*?)\)rawliteral"', upload_page, re.DOTALL)
        self.assertTrue(fragments)
        parser = VisibleText()
        for fragment in fragments:
            parser.feed(fragment)
        self.assertEqual(parser.texts - self.dutch.keys(), set())

    def test_literal_dynamic_messages_have_a_translation(self):
        messages = set()
        for path in DATA.iterdir():
            if path.suffix not in (".html", ".js"):
                continue
            text = path.read_text(encoding="utf-8-sig")
            messages.update(re.findall(r"""\bt\(\s*['"]([^'"\n]+)['"]""", text))
        self.assertEqual(messages - self.dutch.keys(), set())


if __name__ == "__main__":
    unittest.main()
