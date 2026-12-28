"""Give upstream's tests the catalog without our settings. See lfa2_catalog.py."""
import pytest

from lfa2_catalog import write_upstream_catalog


@pytest.fixture(scope="session")
def upstream_catalog(tmp_path_factory):
  return write_upstream_catalog(tmp_path_factory.mktemp("upstream_catalog"))


@pytest.fixture(autouse=True)
def use_upstream_catalog(request, monkeypatch, upstream_catalog):
  if request.module.__name__.endswith("test_lfa2_catalog"):
    return
  for tool in ("GENERATOR", "CI_CHECK"):
    if hasattr(request.module, tool):
      monkeypatch.setattr(getattr(request.module, tool), "DEFAULT_CATALOG", upstream_catalog)
