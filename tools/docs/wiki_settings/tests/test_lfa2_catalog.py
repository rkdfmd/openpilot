"""The whole catalog of this fork: upstream's settings and ours. See lfa2_catalog.py."""
import json

from lfa2_catalog import CATALOG, LFA2_SETTINGS, without_lfa2
from test_generate import COMMIT, STAMP
from test_generate import GENERATOR as GENERATE
from test_generate import VALIDATOR as VALIDATE

LOCALES = ("ko", "en", "zh")


def test_every_setting_gets_valid_wiki_pages():
  names = [item["name"] for item in json.loads(CATALOG.read_text(encoding="utf-8"))["params"]]
  assert LFA2_SETTINGS <= set(names)

  result = GENERATE.generate(CATALOG, catalog_commit=COMMIT, generated_at=STAMP)

  assert LFA2_SETTINGS <= set(result.generated_settings)
  setting_pages = [name for name in result.pages if GENERATE.GENERATED_PAGE_RE.fullmatch(name)]
  assert len(setting_pages) == len(result.generated_settings) * len(LOCALES)
  for name, text in result.pages.items():
    if name.endswith(".md"):
      assert VALIDATE.validate_wiki_markdown(text) == [], name


def test_only_our_settings_are_hidden_from_upstream_tests():
  catalog = json.loads(CATALOG.read_text(encoding="utf-8"))
  left = without_lfa2(catalog)
  hidden = {item["name"] for item in catalog["params"]} - {item["name"] for item in left["params"]}
  assert hidden == LFA2_SETTINGS
  assert not {item.get("detail_parent") for item in left["params"]} & LFA2_SETTINGS
